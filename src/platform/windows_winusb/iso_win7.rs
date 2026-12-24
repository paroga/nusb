// Windows 7 does not have the WinUSB functions for isochronous transfers. Importing them would
// prevent the program from starting.

use std::ffi::c_void;

use windows_sys::Win32::{
    Devices::Usb::{USBD_ISO_PACKET_DESCRIPTOR, WINUSB_INTERFACE_HANDLE},
    Foundation::{SetLastError, ERROR_INVALID_PARAMETER, FALSE},
    System::IO::OVERLAPPED,
};

use crate::{Error, ErrorKind};

/// Called when opening an isochronous endpoint. As this fails, the other functions are not used, but
/// return an error as well.
pub(super) fn max_bytes_per_interval(
    _winusb_handle: WINUSB_INTERFACE_HANDLE,
    _alt_setting: u8,
    _endpoint: u8,
) -> Result<u32, Error> {
    Err(Error::new(
        ErrorKind::Unsupported,
        "isochronous transfers are not supported on Windows 7",
    ))
}

pub(super) enum RegisteredBuffer {}

impl RegisteredBuffer {
    pub(super) unsafe fn register(
        _winusb_handle: WINUSB_INTERFACE_HANDLE,
        _endpoint: u8,
        _buf: *mut u8,
        _len: u32,
    ) -> Result<RegisteredBuffer, u32> {
        Err(ERROR_INVALID_PARAMETER)
    }

    pub(super) fn handle(&self) -> *mut c_void {
        match *self {}
    }
}

pub(super) unsafe fn read(
    _buffer: *mut c_void,
    _len: u32,
    _continue_stream: bool,
    _packets: *mut USBD_ISO_PACKET_DESCRIPTOR,
    _packet_count: u32,
    _overlapped: *mut OVERLAPPED,
) -> i32 {
    unsafe { SetLastError(ERROR_INVALID_PARAMETER) };
    FALSE
}

pub(super) unsafe fn write(
    _buffer: *mut c_void,
    _len: u32,
    _continue_stream: bool,
    _overlapped: *mut OVERLAPPED,
) -> i32 {
    unsafe { SetLastError(ERROR_INVALID_PARAMETER) };
    FALSE
}
