//! WinUSB isochronous functions, which require Windows 8.1.

use std::{ffi::c_void, mem, ptr::null_mut};

use log::warn;
use windows_sys::Win32::{
    Devices::Usb::{
        WinUsb_QueryPipeEx, WinUsb_ReadIsochPipeAsap, WinUsb_RegisterIsochBuffer,
        WinUsb_UnregisterIsochBuffer, WinUsb_WriteIsochPipeAsap, USBD_ISO_PACKET_DESCRIPTOR,
        WINUSB_INTERFACE_HANDLE, WINUSB_PIPE_INFORMATION_EX,
    },
    Foundation::{GetLastError, TRUE},
    System::IO::OVERLAPPED,
};

use crate::{Error, ErrorKind};

/// Get the `MaximumBytesPerInterval` of a pipe.
pub(super) fn max_bytes_per_interval(
    winusb_handle: WINUSB_INTERFACE_HANDLE,
    alt_setting: u8,
    endpoint: u8,
) -> Result<u32, Error> {
    for index in 0..=u8::MAX {
        let mut info: WINUSB_PIPE_INFORMATION_EX = unsafe { mem::zeroed() };
        if unsafe { WinUsb_QueryPipeEx(winusb_handle, alt_setting, index, &mut info) } != TRUE {
            let err = unsafe { GetLastError() };
            return Err(Error::new_os(
                ErrorKind::Other,
                "failed to query isochronous endpoint",
                err,
            ));
        }
        if info.PipeId == endpoint {
            return Ok(info.MaximumBytesPerInterval);
        }
    }
    Err(Error::new(ErrorKind::NotFound, "endpoint not found"))
}

/// A buffer registered for isochronous transfers.
pub(super) struct RegisteredBuffer(*mut c_void);

unsafe impl Send for RegisteredBuffer {}
unsafe impl Sync for RegisteredBuffer {}

impl RegisteredBuffer {
    /// SAFETY: `buf` must be valid for `len` bytes until this is dropped.
    pub(super) unsafe fn register(
        winusb_handle: WINUSB_INTERFACE_HANDLE,
        endpoint: u8,
        buf: *mut u8,
        len: u32,
    ) -> Result<RegisteredBuffer, u32> {
        let mut handle = null_mut();
        unsafe {
            if WinUsb_RegisterIsochBuffer(winusb_handle, endpoint, buf, len, &mut handle) == TRUE {
                Ok(RegisteredBuffer(handle))
            } else {
                Err(GetLastError())
            }
        }
    }

    pub(super) fn handle(&self) -> *mut c_void {
        self.0
    }
}

impl Drop for RegisteredBuffer {
    fn drop(&mut self) {
        if unsafe { WinUsb_UnregisterIsochBuffer(self.0) } != TRUE {
            let err = unsafe { GetLastError() };
            warn!("Failed to unregister isochronous buffer: error {err:x}");
        }
    }
}

/// SAFETY: `buffer` must be the handle of an [`RegisteredBuffer`] of `len` bytes. It, `packets` and
/// `overlapped` must remain valid until the transfer completes.
pub(super) unsafe fn read(
    buffer: *mut c_void,
    len: u32,
    continue_stream: bool,
    packets: *mut USBD_ISO_PACKET_DESCRIPTOR,
    packet_count: u32,
    overlapped: *mut OVERLAPPED,
) -> i32 {
    unsafe {
        WinUsb_ReadIsochPipeAsap(
            buffer,
            0,
            len,
            continue_stream.into(),
            packet_count,
            packets,
            overlapped,
        )
    }
}

/// SAFETY: as for [`read`].
pub(super) unsafe fn write(
    buffer: *mut c_void,
    len: u32,
    continue_stream: bool,
    overlapped: *mut OVERLAPPED,
) -> i32 {
    unsafe { WinUsb_WriteIsochPipeAsap(buffer, 0, len, continue_stream.into(), overlapped) }
}
