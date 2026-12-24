use std::{
    cell::UnsafeCell,
    mem::{self, ManuallyDrop},
    sync::Arc,
};

use windows_sys::Win32::{
    Devices::Usb::USBD_ISO_PACKET_DESCRIPTOR,
    Foundation::{
        ERROR_BAD_COMMAND, ERROR_DEVICE_NOT_CONNECTED, ERROR_FILE_NOT_FOUND, ERROR_GEN_FAILURE,
        ERROR_INVALID_PARAMETER, ERROR_NO_SUCH_DEVICE, ERROR_OPERATION_ABORTED,
        ERROR_REQUEST_ABORTED, ERROR_SEM_TIMEOUT, ERROR_SUCCESS, ERROR_TIMEOUT,
    },
    System::IO::OVERLAPPED,
};

use super::{device::IsoRegistration, threadpool::Timer, Interface};
use crate::transfer::{
    iso::IsoPacket, Buffer, Completion, Direction, IsoBuffer, IsoCompletion, TransferError,
};

/// `USBD_STATUS_ISO_NOT_ACCESSED_BY_HW`
const ISO_PACKET_NOT_EXECUTED: i32 = 0xC002_0000_u32 as i32;

pub(crate) fn transfer_error_from_win32(e: u32) -> Result<(), TransferError> {
    match e {
        ERROR_SUCCESS => Ok(()),
        ERROR_GEN_FAILURE => Err(TransferError::Stall),
        ERROR_REQUEST_ABORTED | ERROR_TIMEOUT | ERROR_SEM_TIMEOUT | ERROR_OPERATION_ABORTED => {
            Err(TransferError::Cancelled)
        }
        ERROR_BAD_COMMAND
        | ERROR_FILE_NOT_FOUND
        | ERROR_DEVICE_NOT_CONNECTED
        | ERROR_NO_SUCH_DEVICE => Err(TransferError::Disconnected),
        ERROR_INVALID_PARAMETER => Err(TransferError::InvalidArgument),
        e => Err(TransferError::Unknown(e)),
    }
}

#[repr(C)]
pub struct TransferData {
    // first member of repr(C) struct; can cast pointer between types
    // `UnsafeCell` because the OS can touch it while we have `&TransferData`
    pub(crate) overlapped: UnsafeCell<OVERLAPPED>,

    pub(crate) buf: *mut u8,
    pub(crate) endpoint: u8,
    pub(crate) capacity: u32,
    pub(crate) requested_len: u32,
    pub(crate) actual_len: u32,
    pub(crate) error: Result<(), TransferError>,

    pub(crate) intf: Arc<Interface>,
    pub(crate) timeout: Option<Timer>,

    /// The packets of an isochronous transfer
    packets: Vec<IsoPacket>,
    /// The result of each of `packets`. Only filled in by the OS for IN transfers.
    pub(super) iso_packets: Vec<USBD_ISO_PACKET_DESCRIPTOR>,
    /// The registration of `buf`, for an isochronous transfer
    pub(super) iso_registration: Option<Result<IsoRegistration, TransferError>>,
}

unsafe impl Send for TransferData {}
unsafe impl Sync for TransferData {}

impl TransferData {
    pub(crate) fn new(intf: Arc<Interface>, endpoint: u8) -> TransferData {
        let mut empty = ManuallyDrop::new(Vec::with_capacity(0));

        TransferData {
            overlapped: unsafe { mem::zeroed() },
            buf: empty.as_mut_ptr(),
            capacity: 0,
            requested_len: 0,
            actual_len: 0,
            intf,
            endpoint,
            timeout: None,
            packets: Vec::new(),
            iso_packets: Vec::new(),
            iso_registration: None,
            error: Ok(()),
        }
    }

    pub fn set_buffer(&mut self, buf: Buffer) {
        debug_assert!(self.capacity == 0);
        let buf = ManuallyDrop::new(buf);
        self.capacity = buf.capacity;
        self.buf = buf.ptr;
        self.actual_len = 0;
        self.requested_len = match Direction::from_address(self.endpoint) {
            Direction::Out => buf.len,
            Direction::In => buf.requested_len,
        };
    }

    pub fn set_iso_buffer(&mut self, buf: IsoBuffer) {
        self.set_buffer(buf.data);
        self.iso_registration = Some(buf.registration);
        self.packets = buf.packets;
        self.iso_packets.clear();
        self.iso_packets.resize(
            self.packets.len(),
            USBD_ISO_PACKET_DESCRIPTOR {
                Offset: 0,
                Length: 0,
                Status: ISO_PACKET_NOT_EXECUTED,
            },
        );
    }

    pub fn take_completion(&mut self) -> Completion {
        let status = mem::replace(&mut self.error, Ok(()));

        let mut empty = ManuallyDrop::new(Vec::new());
        let ptr = mem::replace(&mut self.buf, empty.as_mut_ptr());
        let capacity = mem::replace(&mut self.capacity, 0);
        let requested_len = mem::replace(&mut self.requested_len, 0);
        let actual_len = mem::replace(&mut self.actual_len, 0);
        let len = match Direction::from_address(self.endpoint) {
            Direction::Out => requested_len,
            Direction::In => actual_len,
        };

        Completion {
            status,
            actual_len: actual_len as usize,
            buffer: Buffer {
                ptr,
                len,
                requested_len,
                capacity,
                allocator: crate::transfer::Allocator::Default,
            },
        }
    }

    pub fn take_iso_completion(&mut self) -> IsoCompletion {
        let mut packets = mem::take(&mut self.packets);
        match Direction::from_address(self.endpoint) {
            Direction::In => set_iso_in_results(&mut packets, &self.iso_packets, self.error),
            // WinUSB doesn't have a result for each packet.
            Direction::Out => {
                for p in &mut packets {
                    p.actual_len = self.error.map_or(0, |()| p.requested_len);
                    p.status = self.error;
                }
            }
        }
        let registration = self.iso_registration.take().unwrap();
        let Completion { buffer, status, .. } = self.take_completion();
        IsoCompletion {
            buffer: IsoBuffer {
                registration,
                ..IsoBuffer::from_transfer(buffer, packets)
            },
            status,
        }
    }
}

impl Drop for TransferData {
    fn drop(&mut self) {
        // Unregister the buffer before freeing it.
        self.iso_registration = None;
        unsafe {
            drop(Vec::from_raw_parts(self.buf, 0, self.capacity as usize));
        }
    }
}

fn set_iso_in_results(
    packets: &mut [IsoPacket],
    results: &[USBD_ISO_PACKET_DESCRIPTOR],
    status: Result<(), TransferError>,
) {
    let mut end = 0;
    for (p, r) in packets.iter_mut().zip(results) {
        let start = end;
        end += p.requested_len;
        p.actual_len = r.Length;
        p.status = match (r.Status, status) {
            (0, _) if r.Offset == start => Ok(()),
            (0, _) => Err(TransferError::Fault),
            // The transfer was rejected or cancelled before this packet.
            (ISO_PACKET_NOT_EXECUTED, Err(e)) => Err(e),
            (e, _) => Err(TransferError::Unknown(e as u32)),
        };
    }
}

#[test]
fn test_iso_in_results() {
    let result = |offset, length, status| USBD_ISO_PACKET_DESCRIPTOR {
        Offset: offset,
        Length: length,
        Status: status,
    };
    let results = [
        result(0, 3, 0),
        result(8, 0, 0),
        result(0, 0, ISO_PACKET_NOT_EXECUTED),
    ];
    let packets = |status| {
        let mut buffer = IsoBuffer::new(Buffer::new(24), 3, 8);
        set_iso_in_results(&mut buffer.packets, &results, status);
        buffer
    };
    let (first, second) = (Ok(&[0; 3][..]), Ok(&[][..]));
    let missed = Err(TransferError::Unknown(ISO_PACKET_NOT_EXECUTED as u32));
    assert!(packets(Ok(())).packets().eq([first, second, missed]));
    let cancelled = Err(TransferError::Cancelled);
    assert!(packets(cancelled.map(|_: &[u8]| ()))
        .packets()
        .eq([first, second, cancelled]));
}
