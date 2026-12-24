use std::{
    alloc::{self, Layout},
    mem::{self, ManuallyDrop},
    ptr::null_mut,
    slice,
    time::Instant,
};

use rustix::io::Errno;

use crate::{
    descriptors::TransferType,
    transfer::{
        internal::Pending, iso::IsoPacket, Allocator, Buffer, Completion, ControlIn, ControlOut,
        Direction, IsoBuffer, IsoCompletion, TransferError, SETUP_PACKET_SIZE,
    },
};

use super::{
    errno_to_transfer_error,
    usbfs::{
        IsoPacketDesc, Urb, USBDEVFS_URB_ISO_ASAP, USBDEVFS_URB_TYPE_BULK,
        USBDEVFS_URB_TYPE_CONTROL, USBDEVFS_URB_TYPE_INTERRUPT, USBDEVFS_URB_TYPE_ISO,
    },
};

/// The status the kernel gives to isochronous packets before they are executed. Also set before
/// submitting, so that it remains if the kernel rejects the transfer.
const ISO_PACKET_NOT_EXECUTED: u32 = -Errno::XDEV.raw_os_error() as u32;

/// Linux-specific transfer state.
///
/// This logically contains a `Vec` with urb.buffer and capacity.
/// It also owns the `urb` allocation itself, which is stored out-of-line
/// to enable isochronous transfers to allocate the variable-length
/// `iso_packet_desc` array.
pub struct TransferData {
    urb: *mut Urb,
    /// Number of `iso_packet_desc` allocated behind `urb`, which may be more than `packets`
    iso_capacity: usize,
    /// The packets of an isochronous transfer
    packets: Vec<IsoPacket>,
    capacity: u32,
    allocator: Allocator,
    pub(crate) deadline: Option<Instant>,
}

unsafe impl Send for TransferData {}
unsafe impl Sync for TransferData {}

impl TransferData {
    pub(super) fn new(endpoint: u8, ep_type: TransferType) -> TransferData {
        let ep_type = match ep_type {
            TransferType::Control => USBDEVFS_URB_TYPE_CONTROL,
            TransferType::Interrupt => USBDEVFS_URB_TYPE_INTERRUPT,
            TransferType::Bulk => USBDEVFS_URB_TYPE_BULK,
            TransferType::Isochronous => USBDEVFS_URB_TYPE_ISO,
        };

        let mut empty = ManuallyDrop::new(Vec::new());

        TransferData {
            urb: alloc_urb(
                Urb {
                    ep_type,
                    endpoint,
                    status: 0,
                    flags: 0,
                    buffer: empty.as_mut_ptr(),
                    buffer_length: 0,
                    actual_length: 0,
                    start_frame: 0,
                    number_of_packets_or_stream_id: 0,
                    error_count: 0,
                    signr: 0,
                    usercontext: null_mut(),
                },
                0,
            ),
            iso_capacity: 0,
            packets: Vec::new(),
            capacity: 0,
            allocator: Allocator::Default,
            deadline: None,
        }
    }

    pub(super) fn new_control_out(data: ControlOut) -> TransferData {
        let mut t = TransferData::new(0x00, TransferType::Control);
        let mut buffer = Buffer::new(SETUP_PACKET_SIZE.checked_add(data.data.len()).unwrap());
        buffer.extend_from_slice(&data.setup_packet());
        buffer.extend_from_slice(data.data);
        t.set_buffer(buffer);
        t
    }

    pub(super) fn new_control_in(data: ControlIn) -> TransferData {
        let mut t = TransferData::new(0x80, TransferType::Control);
        let mut buffer = Buffer::new(SETUP_PACKET_SIZE.checked_add(data.length as usize).unwrap());
        buffer.extend_from_slice(&data.setup_packet());
        t.set_buffer(buffer);
        t
    }

    pub fn set_buffer(&mut self, buf: Buffer) {
        debug_assert!(self.capacity == 0);
        let buf = ManuallyDrop::new(buf);
        self.capacity = buf.capacity;
        self.urb_mut().buffer = buf.ptr;
        self.urb_mut().actual_length = 0;
        self.urb_mut().buffer_length = match Direction::from_address(self.urb().endpoint) {
            Direction::Out => buf.len as i32,
            Direction::In => buf.requested_len as i32,
        };
        self.allocator = buf.allocator;
    }

    /// Set the buffer of an isochronous transfer, which starts a new stream with `begin`.
    pub fn set_iso_buffer(&mut self, buf: IsoBuffer, begin: bool) {
        let IsoBuffer { data, packets, .. } = buf;
        if packets.len() > self.iso_capacity {
            let urb = alloc_urb(unsafe { self.urb.read() }, packets.len());
            unsafe { free_urb(self.urb, self.iso_capacity) };
            self.urb = urb;
            self.iso_capacity = packets.len();
        }
        for (desc, p) in self.iso_packets().zip(&packets) {
            *desc = IsoPacketDesc {
                length: p.requested_len,
                actual_length: 0,
                status: ISO_PACKET_NOT_EXECUTED,
            };
        }
        self.urb_mut().number_of_packets_or_stream_id = packets.len() as u32;
        self.urb_mut().flags = if begin { USBDEVFS_URB_ISO_ASAP } else { 0 };
        self.set_buffer(data);
        self.packets = packets;
    }

    pub fn take_completion(&mut self) -> Completion {
        let status = self.status();
        let requested_len = self.urb().buffer_length as u32;
        let actual_len = self.urb().actual_length as usize;
        let len = match Direction::from_address(self.urb().endpoint) {
            Direction::Out => self.urb().buffer_length as u32,
            Direction::In => self.urb().actual_length as u32,
        };

        let mut empty = ManuallyDrop::new(Vec::new());
        let ptr = mem::replace(&mut self.urb_mut().buffer, empty.as_mut_ptr());
        let capacity = mem::replace(&mut self.capacity, 0);
        self.urb_mut().buffer_length = 0;
        self.urb_mut().actual_length = 0;
        let allocator = mem::replace(&mut self.allocator, Allocator::Default);

        Completion {
            status,
            actual_len,
            buffer: Buffer {
                ptr,
                len,
                requested_len,
                capacity,
                allocator,
            },
        }
    }

    pub fn take_iso_completion(&mut self) -> IsoCompletion {
        let Completion { buffer, status, .. } = self.take_completion();

        let mut packets = mem::take(&mut self.packets);
        for (p, desc) in packets.iter_mut().zip(self.iso_packets()) {
            p.actual_len = desc.actual_length;
            p.status = match status {
                // The transfer was rejected or cancelled before this packet.
                Err(e) if desc.status == ISO_PACKET_NOT_EXECUTED => Err(e),
                _ => status_to_result(desc.status as i32),
            };
        }

        IsoCompletion {
            buffer: IsoBuffer::from_transfer(buffer, packets),
            status,
        }
    }

    #[inline]
    pub(super) fn urb(&self) -> &Urb {
        unsafe { &*self.urb }
    }

    #[inline]
    pub(super) fn urb_mut(&mut self) -> &mut Urb {
        unsafe { &mut *self.urb }
    }

    #[inline]
    pub(super) fn urb_ptr(&self) -> *mut Urb {
        self.urb
    }

    #[inline]
    pub fn status(&self) -> Result<(), TransferError> {
        status_to_result(self.urb().status)
    }

    #[inline]
    pub fn control_in_data(&self) -> &[u8] {
        debug_assert!(self.urb().endpoint == 0x80);
        let urb = self.urb();
        unsafe {
            slice::from_raw_parts(
                urb.buffer.add(SETUP_PACKET_SIZE),
                urb.actual_length as usize,
            )
        }
    }

    #[inline]
    fn iso_packets(&mut self) -> impl ExactSizeIterator<Item = &mut IsoPacketDesc> {
        // SAFETY: `urb` is allocated with `iso_capacity` initialized descriptors behind it.
        unsafe {
            core::slice::from_raw_parts_mut(
                self.urb.add(1).cast::<IsoPacketDesc>(),
                self.iso_capacity,
            )
            .into_iter()
        }
    }
}

impl Pending<TransferData> {
    pub fn urb_ptr(&self) -> *mut Urb {
        // Get urb pointer without dereferencing as `TransferData`, because
        // it may be mutably aliased.
        unsafe { *(&raw mut (*self.as_ptr()).urb) }
    }
}

fn status_to_result(status: i32) -> Result<(), TransferError> {
    if status == 0 {
        return Ok(());
    }

    // It's sometimes positive, sometimes negative, but rustix panics if negative.
    Err(errno_to_transfer_error(Errno::from_raw_os_error(
        status.abs(),
    )))
}

impl Drop for TransferData {
    fn drop(&mut self) {
        unsafe {
            drop(self.take_completion());
            free_urb(self.urb, self.iso_capacity);
        }
    }
}

fn urb_layout(packets: usize) -> Layout {
    let packets = Layout::array::<IsoPacketDesc>(packets).unwrap();
    let (layout, offset) = Layout::new::<Urb>().extend(packets).unwrap();
    debug_assert_eq!(offset, mem::size_of::<Urb>());
    layout.pad_to_align()
}

/// Allocate `urb` followed by `packets` zeroed packet descriptors.
fn alloc_urb(urb: Urb, packets: usize) -> *mut Urb {
    let layout = urb_layout(packets);
    // SAFETY: the layout is not empty, and starts with an `Urb`.
    unsafe {
        let ptr = alloc::alloc_zeroed(layout).cast::<Urb>();
        if ptr.is_null() {
            alloc::handle_alloc_error(layout);
        }
        ptr.write(urb);
        ptr
    }
}

/// SAFETY: `urb` must be from `alloc_urb` with the same `packets`, and not be pending.
unsafe fn free_urb(urb: *mut Urb, packets: usize) {
    unsafe { alloc::dealloc(urb.cast(), urb_layout(packets)) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Set the actual length and status of the first packets, as the kernel does.
    fn complete_packets(t: &mut TransferData, results: &[(u32, i32)]) {
        for (p, &(actual_length, status)) in t.iso_packets().zip(results) {
            p.actual_length = actual_length;
            p.status = status as u32;
        }
    }

    const EPROTO: i32 = -71;

    fn iso_buffer(packets: usize, packet_len: usize) -> IsoBuffer {
        IsoBuffer::new(Buffer::new(packets * packet_len), packets, packet_len)
    }

    #[test]
    fn iso_completion() {
        let mut t = TransferData::new(0x81, TransferType::Isochronous);
        for packets in [2, 4, 4, 1] {
            let mut buf = iso_buffer(packets, 8);
            // Also when reusing the buffer
            for value in [7, 9] {
                t.set_iso_buffer(buf, true);
                assert_eq!(t.urb().number_of_packets_or_stream_id, packets as u32);
                assert_eq!(t.urb().buffer_length, 8 * packets as i32);
                unsafe { t.urb().buffer.write_bytes(value, 8 * packets) };

                let mut results = vec![(3, 0); packets - 1];
                results.push((3, EPROTO));
                complete_packets(&mut t, &results);
                t.urb_mut().actual_length = 3 * packets as i32;

                let c = t.take_iso_completion();
                let data = [value; 3];
                let mut expected = vec![Ok(&data[..]); packets - 1];
                expected.push(Err(TransferError::Fault));
                assert!(c.buffer.packets().eq(expected));
                buf = c.buffer;
            }
        }
        // Nothing received
        t.set_iso_buffer(iso_buffer(2, 8), true);
        complete_packets(&mut t, &[(0, 0), (0, 0)]);
        let c = t.take_iso_completion();
        assert!(c.buffer.packets().eq([Ok(&[][..]); 2]));
    }

    #[test]
    fn iso_completion_out() {
        let mut t = TransferData::new(0x01, TransferType::Isochronous);
        let lens = [2, 0, 3, 1];
        let mut buf = iso_buffer(2, 8);
        buf.set_packet_lens(lens);
        for (p, value) in buf.packets_mut().zip(1..) {
            p.fill(value);
        }
        t.set_iso_buffer(buf, true);
        assert_eq!(t.urb().number_of_packets_or_stream_id, 4);
        assert_eq!(t.urb().buffer_length, 6);
        assert!(t.iso_packets().map(|p| p.length as usize).eq(lens));
        complete_packets(&mut t, &[(2, 0), (0, 0), (3, 0), (1, EPROTO)]);
        t.urb_mut().actual_length = 5;
        let mut c = t.take_iso_completion();
        assert!(c.buffer.packets().eq([
            Ok(&[1; 2][..]),
            Ok(&[][..]),
            Ok(&[3; 3][..]),
            Err(TransferError::Fault)
        ]));
        // Can use the whole buffer again
        c.buffer.set_packet_lens([8, 8]);
    }

    #[test]
    fn iso_begin() {
        let mut t = TransferData::new(0x81, TransferType::Isochronous);
        for (begin, flags) in [(true, USBDEVFS_URB_ISO_ASAP), (false, 0)] {
            t.set_iso_buffer(iso_buffer(2, 8), begin);
            assert_eq!(t.urb().flags, flags);
            t.take_iso_completion();
        }
    }

    #[test]
    fn iso_drop_pending() {
        let mut t = TransferData::new(0x81, TransferType::Isochronous);
        t.set_iso_buffer(iso_buffer(2, 8), true);
    }

    #[test]
    fn iso_not_executed() {
        for endpoint in [0x81, 0x01] {
            let mut t = TransferData::new(endpoint, TransferType::Isochronous);

            // Rejected by the kernel: no packet was executed.
            t.set_iso_buffer(iso_buffer(2, 8), true);
            t.urb_mut().status = Errno::INVAL.raw_os_error();
            let c = t.take_iso_completion();
            assert_eq!(c.status, Err(TransferError::InvalidArgument));
            let error = Err(TransferError::InvalidArgument);
            assert!(c.buffer.packets().eq([error; 2]));

            // Cancelled after the first packet.
            t.set_iso_buffer(iso_buffer(2, 8), true);
            complete_packets(&mut t, &[(8, 0)]);
            t.urb_mut().actual_length = 8;
            t.urb_mut().status = -Errno::NOENT.raw_os_error();
            let c = t.take_iso_completion();
            let error = Err(TransferError::Cancelled);
            assert!(c.buffer.packets().eq([Ok(&[0; 8][..]), error]));

            // The host controller missed the interval of the second packet.
            t.set_iso_buffer(iso_buffer(2, 8), true);
            complete_packets(&mut t, &[(8, 0)]);
            t.urb_mut().actual_length = 8;
            t.urb_mut().status = 0;
            let c = t.take_iso_completion();
            assert_eq!(c.status, Ok(()));
            assert_eq!(
                c.buffer.packets().last(),
                Some(Err(TransferError::Unknown(
                    Errno::XDEV.raw_os_error() as u32
                )))
            );
        }
    }
}
