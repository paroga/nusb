use std::{
    collections::VecDeque,
    ffi::c_void,
    sync::{
        atomic::{AtomicU8, AtomicUsize, Ordering},
        Arc, Mutex,
    },
    task::{Context, Poll},
    time::Duration,
};

use io_kit_sys::ret::{kIOReturnSuccess, IOReturn};
use log::{debug, error, warn};

use crate::{
    bitset::EndpointBitSet,
    descriptors::{ConfigurationDescriptor, DeviceDescriptor, EndpointDescriptor},
    maybe_future::blocking::Blocking,
    transfer::{
        internal::{
            notify_completion, take_completed_from_queue, Idle, Notify, Pending, TransferFuture,
        },
        Buffer, Completion, ControlIn, ControlOut, Direction, IsoBuffer, IsoCompletion,
        TransferError,
    },
    DeviceInfo, Error, ErrorKind, MaybeFuture, Speed,
};

use super::{
    enumeration::{device_descriptor_from_fields, get_integer_property, service_by_registry_id},
    events::{add_event_source, EventRegistration},
    iokit::call_iokit_function,
    iokit_c::IOUSBDevRequestTO,
    iokit_usb::{IoKitDevice, IoKitInterface},
    transfer::iso_frame_span,
    LowLatencyBuffer, TransferData,
};

pub(crate) struct MacDevice {
    _event_registration: EventRegistration,
    pub(super) device: IoKitDevice,
    device_descriptor: DeviceDescriptor,
    config_descriptors: Vec<Vec<u8>>,
    speed: Option<Speed>,
    active_config: AtomicU8,
    is_open_exclusive: Mutex<bool>,
    claimed_interfaces: AtomicUsize,
}

// `get_configuration` does IO, so avoid it in the common case that:
//    * the device has a single configuration
//    * the device has at least one interface, indicating that it is configured
fn guess_active_config(configs: &[Vec<u8>], dev: &IoKitDevice) -> Option<u8> {
    if configs.len() != 1 {
        return None;
    }
    let mut intf = dev.create_interface_iterator().ok()?;
    intf.next()?;
    configs[0].get(5).copied() // get bConfigurationValue from descriptor
}

impl MacDevice {
    pub(crate) fn from_device_info(
        d: &DeviceInfo,
    ) -> impl MaybeFuture<Output = Result<Arc<MacDevice>, Error>> + use<> {
        let registry_id = d.registry_id;
        let speed = d.speed;
        Blocking::new(move || {
            log::info!("Opening device from registry id {}", registry_id);
            let service = service_by_registry_id(registry_id)?;
            let device = IoKitDevice::new(&service)?;
            let event_source = device.create_async_event_source().map_err(|e| {
                Error::new_os(ErrorKind::Other, "failed to create async event source", e)
                    .log_error()
            })?;
            let _event_registration = add_event_source(event_source);

            let opened = device
                .open()
                .inspect_err(|err| {
                    log::debug!("Could not open device for exclusive access: 0x{err:08x}");
                })
                .is_ok();

            let device_descriptor = device_descriptor_from_fields(&service).ok_or_else(|| {
                Error::new(
                    ErrorKind::Other,
                    "could not read properties for device descriptor",
                )
            })?;

            let num_configs = device.get_number_of_configurations().map_err(|e| {
                Error::new_os(
                    ErrorKind::Other,
                    "failed to get number of configurations",
                    e,
                )
            })?;

            let config_descriptors: Vec<Vec<u8>> = (0..num_configs)
                .flat_map(|i| {
                    let d = device
                        .get_configuration_descriptor(i)
                        .inspect_err(|e| {
                            log::warn!("failed to get configuration descriptor {i}: {e}");
                        })
                        .ok()?;

                    ConfigurationDescriptor::new(&d).is_some().then_some(d)
                })
                .map(|desc| desc.to_owned())
                .collect();

            let active_config =
                if let Some(active_config) = guess_active_config(&config_descriptors, &device) {
                    log::debug!("Active config from single descriptor is {}", active_config);
                    active_config
                } else {
                    let res = device.get_configuration();
                    log::debug!("Active config from request is {:?}", res);
                    res.unwrap_or(0)
                };

            Ok(Arc::new(MacDevice {
                _event_registration,
                device,
                device_descriptor,
                config_descriptors,
                speed,
                active_config: AtomicU8::new(active_config),
                is_open_exclusive: Mutex::new(opened),
                claimed_interfaces: AtomicUsize::new(0),
            }))
        })
    }

    pub(crate) fn device_descriptor(&self) -> DeviceDescriptor {
        self.device_descriptor.clone()
    }

    pub(crate) fn speed(&self) -> Option<Speed> {
        self.speed
    }

    pub(crate) fn active_configuration_value(&self) -> u8 {
        self.active_config.load(Ordering::SeqCst)
    }

    pub(crate) fn configuration_descriptors(
        &self,
    ) -> impl Iterator<Item = ConfigurationDescriptor<'_>> {
        self.config_descriptors
            .iter()
            .map(|d| ConfigurationDescriptor::new_unchecked(&d[..]))
    }

    fn require_open_exclusive(&self) -> Result<(), Error> {
        let mut is_open_exclusive = self.is_open_exclusive.lock().unwrap();
        if !*is_open_exclusive {
            self.device.open().map_err(|e| match e {
                io_kit_sys::ret::kIOReturnNoDevice => {
                    Error::new_os(ErrorKind::Disconnected, "device disconnected", e)
                }
                _ => Error::new_os(
                    ErrorKind::Other,
                    "could not open device for exclusive access",
                    e,
                ),
            })?;
            *is_open_exclusive = true;
        }

        if self.claimed_interfaces.load(Ordering::Relaxed) != 0 {
            return Err(Error::new(
                ErrorKind::Busy,
                "cannot perform this operation while interfaces are claimed",
            ));
        }

        Ok(())
    }

    pub(crate) fn set_configuration(
        self: Arc<Self>,
        configuration: u8,
    ) -> impl MaybeFuture<Output = Result<(), Error>> + use<> {
        Blocking::new(move || {
            self.require_open_exclusive()?;
            self.device
                .set_configuration(configuration)
                .map_err(|e| match e {
                    io_kit_sys::ret::kIOReturnNoDevice => {
                        Error::new_os(ErrorKind::Disconnected, "device disconnected", e)
                    }
                    io_kit_sys::ret::kIOReturnNotFound => {
                        Error::new_os(ErrorKind::NotFound, "configuration not found", e)
                    }
                    _ => Error::new_os(ErrorKind::Other, "failed to set configuration", e),
                })?;
            log::debug!("Set configuration {configuration}");
            self.active_config.store(configuration, Ordering::SeqCst);
            Ok(())
        })
    }

    pub(crate) fn reset(self: Arc<Self>) -> impl MaybeFuture<Output = Result<(), Error>> + use<> {
        Blocking::new(move || {
            self.require_open_exclusive()?;
            self.device.reset().map_err(|e| match e {
                io_kit_sys::ret::kIOReturnNoDevice => {
                    Error::new_os(ErrorKind::Disconnected, "device disconnected", e)
                }
                _ => Error::new_os(ErrorKind::Other, "failed to reset device", e),
            })
        })
    }

    pub(crate) fn claim_interface(
        self: Arc<Self>,
        interface_number: u8,
    ) -> impl MaybeFuture<Output = Result<Arc<MacInterface>, Error>> + use<> {
        Blocking::new(move || {
            let intf_service = self
                .device
                .create_interface_iterator()
                .map_err(|e| {
                    Error::new_os(ErrorKind::Other, "failed to create interface iterator", e)
                })?
                .find(|io_service| {
                    get_integer_property(io_service, "bInterfaceNumber")
                        == Some(interface_number as i64)
                })
                .ok_or(Error::new(ErrorKind::NotFound, "interface not found"))?;

            let mut interface = IoKitInterface::new(intf_service)?;
            let source = interface.create_async_event_source().map_err(|e| {
                Error::new_os(ErrorKind::Other, "failed to create async event source", e)
                    .log_error()
            })?;
            let _event_registration = add_event_source(source);

            interface.open().map_err(|e| match e {
                io_kit_sys::ret::kIOReturnExclusiveAccess => Error::new_os(
                    ErrorKind::Busy,
                    "could not open interface for exclusive access",
                    e,
                ),
                io_kit_sys::ret::kIOReturnNoDevice => {
                    Error::new_os(ErrorKind::Disconnected, "device disconnected", e)
                }
                _ => Error::new_os(ErrorKind::Other, "failed to open interface", e),
            })?;
            self.claimed_interfaces.fetch_add(1, Ordering::Acquire);

            Ok(Arc::new(MacInterface {
                device: self.clone(),
                interface_number,
                interface,
                state: Mutex::new(InterfaceState::default()),
                _event_registration,
            }))
        })
    }

    pub(crate) fn detach_and_claim_interface(
        self: Arc<Self>,
        interface: u8,
    ) -> impl MaybeFuture<Output = Result<Arc<MacInterface>, Error>> + use<> {
        self.claim_interface(interface)
    }

    pub fn control_in(
        self: Arc<Self>,
        data: ControlIn,
        timeout: Duration,
    ) -> impl MaybeFuture<Output = Result<Vec<u8>, TransferError>> + use<> {
        let timeout = u32::try_from(timeout.as_millis()).unwrap_or(u32::MAX);

        let mut t = TransferData::new();
        t.put_buffer(Buffer::new(data.length as usize), Direction::In);

        let req = IOUSBDevRequestTO {
            bmRequestType: data.request_type(),
            bRequest: data.request,
            wValue: data.value,
            wIndex: data.index,
            wLength: data.length,
            pData: t.buf as *mut c_void,
            wLenDone: 0,
            completionTimeout: timeout,
            noDataTimeout: timeout,
        };

        TransferFuture::new(self, t, |dev, t| dev.submit_control(Direction::In, t, req)).map(
            |mut t| {
                let c = unsafe { t.take_completion(Direction::In) };
                c.status?;
                Ok(c.buffer.into_vec())
            },
        )
    }

    pub fn control_out(
        self: Arc<Self>,
        data: ControlOut,
        timeout: Duration,
    ) -> impl MaybeFuture<Output = Result<(), TransferError>> + use<> {
        let timeout = u32::try_from(timeout.as_millis()).unwrap_or(u32::MAX);

        let mut t = TransferData::new();
        t.put_buffer(Buffer::from(data.data), Direction::Out);

        let req = IOUSBDevRequestTO {
            bmRequestType: data.request_type(),
            bRequest: data.request,
            wValue: data.value,
            wIndex: data.index,
            wLength: u16::try_from(data.data.len()).expect("request too long"),
            pData: t.buf as *mut c_void,
            wLenDone: 0,
            completionTimeout: timeout,
            noDataTimeout: timeout,
        };

        TransferFuture::new(self, t, |dev, t| dev.submit_control(Direction::Out, t, req)).map(
            |mut t| {
                let c = unsafe { t.take_completion(Direction::Out) };
                c.status
            },
        )
    }

    fn submit_control(
        &self,
        dir: Direction,
        mut t: Idle<TransferData>,
        mut req: IOUSBDevRequestTO,
    ) -> Pending<TransferData> {
        t.actual_len = 0;
        assert!(req.pData == t.buf.cast());

        let t = t.pre_submit();
        let ptr = t.as_ptr();

        let res = unsafe {
            call_iokit_function!(
                self.device.raw,
                DeviceRequestAsyncTO(&mut req, Some(transfer_callback), ptr as *mut c_void)
            )
        };

        if res == kIOReturnSuccess {
            debug!("Submitted control {dir:?} {ptr:?}");
        } else {
            error!("Failed to submit control {dir:?} {ptr:?}: {res:x}");
            unsafe {
                // Complete the transfer in the place of the callback
                (*ptr).status = res;
                notify_completion::<TransferData>(ptr);
            }
        }

        t
    }
}

impl Drop for MacDevice {
    fn drop(&mut self) {
        if *self.is_open_exclusive.get_mut().unwrap() {
            match unsafe { call_iokit_function!(self.device.raw, USBDeviceClose()) } {
                io_kit_sys::ret::kIOReturnSuccess => {}
                err => log::debug!("Failed to close device: {err:x}"),
            };
        }
    }
}

pub(crate) struct MacInterface {
    pub(crate) interface_number: u8,
    _event_registration: EventRegistration,
    pub(crate) interface: IoKitInterface,
    pub(crate) device: Arc<MacDevice>,
    state: Mutex<InterfaceState>,
}

#[derive(Default)]
struct InterfaceState {
    alt_setting: u8,
    endpoints_used: EndpointBitSet,
}

impl MacInterface {
    pub fn set_alt_setting(
        self: Arc<Self>,
        alt_setting: u8,
    ) -> impl MaybeFuture<Output = Result<(), Error>> + use<> {
        Blocking::new(move || {
            let mut state = self.state.lock().unwrap();

            if !state.endpoints_used.is_empty() {
                return Err(Error::new(
                    ErrorKind::Busy,
                    "can't change alternate setting while endpoints are in use",
                ));
            }

            self.interface
                .set_alternate_interface(alt_setting)
                .map_err(|e| match e {
                    io_kit_sys::ret::kIOReturnNoDevice => {
                        Error::new_os(ErrorKind::Disconnected, "device disconnected", e)
                    }
                    _ => Error::new_os(ErrorKind::Other, "failed to set alternate interface", e),
                })?;

            debug!(
                "Set interface {} alt setting to {alt_setting}",
                self.interface_number
            );

            state.alt_setting = alt_setting;

            Ok(())
        })
    }

    pub fn get_alt_setting(&self) -> u8 {
        self.state.lock().unwrap().alt_setting
    }

    pub fn control_in(
        self: &Arc<Self>,
        data: ControlIn,
        timeout: Duration,
    ) -> impl MaybeFuture<Output = Result<Vec<u8>, TransferError>> + use<> {
        self.device.clone().control_in(data, timeout)
    }

    pub fn control_out(
        self: &Arc<Self>,
        data: ControlOut,
        timeout: Duration,
    ) -> impl MaybeFuture<Output = Result<(), TransferError>> + use<> {
        self.device.clone().control_out(data, timeout)
    }

    pub fn endpoint(
        self: &Arc<Self>,
        descriptor: EndpointDescriptor,
    ) -> Result<MacEndpoint, Error> {
        let address = descriptor.address();
        let max_packet_size = descriptor.max_packet_size();

        let mut state = self.state.lock().unwrap();

        let Some(pipe_ref) = self.interface.find_pipe_ref(address) else {
            debug!("Endpoint {address:02X} not found in iokit");
            return Err(Error::new(
                ErrorKind::NotFound,
                "specified endpoint does not exist on IOKit interface",
            ));
        };

        if state.endpoints_used.is_set(address) {
            return Err(Error::new(ErrorKind::Busy, "endpoint already in use"));
        }
        state.endpoints_used.set(address);

        Ok(MacEndpoint {
            inner: Arc::new(EndpointInner {
                pipe_ref,
                address,
                interface: self.clone(),
                notify: Notify::new(),
            }),
            max_packet_size,
            interval: descriptor.interval(),
            next_iso_frame: None,
            pending: VecDeque::new(),
            idle_transfers: Vec::new(),
        })
    }

    pub fn release(self: Arc<Self>) -> impl MaybeFuture<Output = Result<(), Error>> + use<> {
        Blocking::new(move || {
            if let Some(this) = Arc::into_inner(self) {
                // USBInterfaceClose only fails on disconnected devices, but we'll ignore
                // those errors to match the behavior of other platforms.
                drop(this);
                Ok(())
            } else {
                Err(Error::new(ErrorKind::Busy, "interface is still in use"))
            }
        })
    }
}

impl Drop for MacInterface {
    fn drop(&mut self) {
        // Expected to fail with kIOReturnNoDevice when the device is disconnected and can be ignored
        if let Err(err) = self.interface.close() {
            debug!("Failed to close interface: {err:x}")
        }
        self.device
            .claimed_interfaces
            .fetch_sub(1, Ordering::Release);
    }
}

pub(crate) struct MacEndpoint {
    inner: Arc<EndpointInner>,
    pub(crate) max_packet_size: usize,

    /// `bInterval` of the endpoint descriptor
    interval: u8,

    /// The bus frame following the last isochronous transfer, or `None` to start a new stream
    next_iso_frame: Option<u64>,

    /// A queue of pending transfers, expected to complete in order
    pending: VecDeque<Pending<TransferData>>,

    /// Completed transfers to use again
    idle_transfers: Vec<Idle<TransferData>>,
}

struct EndpointInner {
    interface: Arc<MacInterface>,
    pipe_ref: u8,
    address: u8,
    notify: Notify,
}

impl MacEndpoint {
    pub(crate) fn endpoint_address(&self) -> u8 {
        self.inner.address
    }

    pub(crate) fn pending(&self) -> usize {
        self.pending.len()
    }

    pub(crate) fn cancel_all(&mut self) {
        self.next_iso_frame = None;
        let r = unsafe {
            call_iokit_function!(
                self.inner.interface.interface.raw,
                AbortPipe(self.inner.pipe_ref)
            )
        };
        debug!(
            "Cancelled all transfers on endpoint {ep:02x}. status={r:x}",
            ep = self.inner.address
        );
    }

    fn get_transfer(&mut self) -> Idle<TransferData> {
        self.idle_transfers
            .pop()
            .unwrap_or_else(|| Idle::new(self.inner.clone(), TransferData::new()))
    }

    fn make_transfer(&mut self, buffer: Buffer) -> Idle<TransferData> {
        let mut transfer = self.get_transfer();
        transfer.put_buffer(buffer, Direction::from_address(self.inner.address));
        transfer
    }

    pub(crate) fn submit(&mut self, buffer: Buffer) {
        let transfer = self.make_transfer(buffer);
        let dir = Direction::from_address(self.inner.address);
        let intf = self.inner.interface.interface.raw;
        let pipe_ref = self.inner.pipe_ref;
        let buf = transfer.buf as *mut c_void;
        let len = transfer.requested_len;

        self.submit_with(transfer, |refcon| unsafe {
            match dir {
                Direction::Out => call_iokit_function!(
                    intf,
                    WritePipeAsync(pipe_ref, buf, len, Some(transfer_callback), refcon)
                ),
                Direction::In => call_iokit_function!(
                    intf,
                    ReadPipeAsync(pipe_ref, buf, len, Some(transfer_callback), refcon)
                ),
            }
        });
    }

    /// Submit a transfer with `start`, which passes it to IOKit with the given `refcon`.
    fn submit_with(
        &mut self,
        transfer: Idle<TransferData>,
        start: impl FnOnce(*mut c_void) -> IOReturn,
    ) {
        let endpoint = self.inner.address;
        let dir = Direction::from_address(endpoint);
        let len = transfer.requested_len;

        let transfer = transfer.pre_submit();
        let ptr = transfer.as_ptr();

        debug!("Submit {dir:?} transfer {ptr:?} of len {len} on endpoint {endpoint:02X}");

        let res = start(ptr as *mut c_void);

        if res != kIOReturnSuccess {
            error!("Failed to submit {dir:?} transfer {ptr:?} of len {len} on endpoint {endpoint:02X}: {res:x}");
            unsafe {
                // Complete the transfer in the place of the callback
                (*ptr).status = res;
                notify_completion::<TransferData>(ptr);
            }
        }

        self.pending.push_back(transfer);
    }

    /// Allocate the data of an [`IsoBuffer`], and the memory for low latency transfers of it.
    pub(crate) fn allocate_iso(
        &self,
        len: usize,
        packets: usize,
    ) -> Option<(LowLatencyBuffer, Buffer)> {
        let endpoint = self.inner.address;
        LowLatencyBuffer::new(
            &self.inner.interface,
            Direction::from_address(endpoint),
            len,
            packets,
        )
        .inspect_err(|e| {
            warn!("Failed to allocate low latency buffer of length {len} for endpoint {endpoint:02X}: {e:x}");
        })
        .ok()
    }

    pub(crate) fn begin_iso(&mut self) {
        self.next_iso_frame = None;
    }

    /// Get the bus frame to start an isochronous transfer at, and the one following it.
    fn schedule_iso(&self, transfer: &TransferData) -> Result<(u64, u64), IOReturn> {
        /// Start a new stream this far ahead of the current frame, so that it isn't too late.
        const FRAME_LEAD: u64 = 4;

        let intf = &self.inner.interface;
        let span = intf
            .device
            .speed()
            .filter(|_| transfer.iso_packets_fit())
            .and_then(|speed| iso_frame_span(speed, self.interval, transfer.iso_frames.len()))
            .ok_or(io_kit_sys::ret::kIOReturnBadArgument)?;
        let start = match self.next_iso_frame {
            Some(frame) => frame,
            None => intf.interface.get_bus_frame_number()? + FRAME_LEAD,
        };
        Ok((start, start + span))
    }

    pub(crate) fn submit_iso(&mut self, buffer: IsoBuffer) {
        let endpoint = self.inner.address;
        let dir = Direction::from_address(endpoint);

        let mut transfer = self.get_transfer();
        transfer.put_iso_buffer(buffer, dir);

        let start = match self.schedule_iso(&transfer) {
            Ok((start, next)) => {
                // Also if submitting it fails, as the next transfer may not be too late.
                self.next_iso_frame = Some(next);
                start
            }
            Err(e) => {
                error!("Failed to schedule isochronous transfer on endpoint {endpoint:02X}: {e:x}");
                transfer.status = e;
                self.pending.push_back(transfer.simulate_complete());
                return;
            }
        };

        let low_latency = transfer.low_latency_frames(&self.inner.interface, dir);
        let count = transfer.iso_frames.len() as u32;
        debug!(
            "Submit {count} packets on endpoint {endpoint:02X} at frame {start}, low latency: {}",
            low_latency.is_some()
        );

        let intf = self.inner.interface.interface.raw;
        let pipe_ref = self.inner.pipe_ref;
        let buf = transfer.buf as *mut c_void;
        let frames = transfer.iso_frames.as_mut_ptr();
        let callback = Some(iso_transfer_callback as _);

        self.submit_with(transfer, |refcon| unsafe {
            // With an update frequency of 0, the frames are updated at the end of the transfer.
            match (dir, low_latency) {
                (Direction::Out, None) => call_iokit_function!(
                    intf,
                    WriteIsochPipeAsync(pipe_ref, buf, start, count, frames, callback, refcon)
                ),
                (Direction::In, None) => call_iokit_function!(
                    intf,
                    ReadIsochPipeAsync(pipe_ref, buf, start, count, frames, callback, refcon)
                ),
                (Direction::Out, Some(frames)) => call_iokit_function!(
                    intf,
                    LowLatencyWriteIsochPipeAsync(
                        pipe_ref, buf, start, count, 0, frames, callback, refcon
                    )
                ),
                (Direction::In, Some(frames)) => call_iokit_function!(
                    intf,
                    LowLatencyReadIsochPipeAsync(
                        pipe_ref, buf, start, count, 0, frames, callback, refcon
                    )
                ),
            }
        });
    }

    pub(crate) fn submit_err(&mut self, buffer: Buffer, err: TransferError) {
        assert_eq!(err, TransferError::InvalidArgument);
        let mut transfer = self.make_transfer(buffer);
        transfer.status = io_kit_sys::ret::kIOReturnBadArgument;
        self.pending.push_back(transfer.simulate_complete());
    }

    fn poll_next<T>(
        &mut self,
        cx: &mut Context,
        take: unsafe fn(&mut TransferData, Direction) -> T,
    ) -> Poll<T> {
        self.inner.notify.subscribe(cx);
        if let Some(mut transfer) = take_completed_from_queue(&mut self.pending) {
            let dir = Direction::from_address(self.inner.address);
            let completion = unsafe { take(&mut transfer, dir) };
            self.idle_transfers.push(transfer);
            Poll::Ready(completion)
        } else {
            Poll::Pending
        }
    }

    pub(crate) fn poll_next_complete(&mut self, cx: &mut Context) -> Poll<Completion> {
        self.poll_next(cx, TransferData::take_completion)
    }

    pub(crate) fn poll_next_iso_complete(&mut self, cx: &mut Context) -> Poll<IsoCompletion> {
        self.poll_next(cx, TransferData::take_iso_completion)
    }

    fn wait_next<T>(
        &mut self,
        timeout: Duration,
        take: unsafe fn(&mut TransferData, Direction) -> T,
    ) -> Option<T> {
        self.inner.notify.wait_timeout(timeout, || {
            take_completed_from_queue(&mut self.pending).map(|mut transfer| {
                let dir = Direction::from_address(self.inner.address);
                let completion = unsafe { take(&mut transfer, dir) };
                self.idle_transfers.push(transfer);
                completion
            })
        })
    }

    pub(crate) fn wait_next_complete(&mut self, timeout: Duration) -> Option<Completion> {
        self.wait_next(timeout, TransferData::take_completion)
    }

    pub(crate) fn wait_next_iso_complete(&mut self, timeout: Duration) -> Option<IsoCompletion> {
        self.wait_next(timeout, TransferData::take_iso_completion)
    }

    pub(crate) fn clear_halt(&mut self) -> impl MaybeFuture<Output = Result<(), Error>> + use<> {
        let inner = self.inner.clone();
        Blocking::new(move || {
            debug!("Clear halt, endpoint {:02x}", inner.address);

            inner
                .interface
                .interface
                .clear_pipe_stall_both_ends(inner.pipe_ref)
                .map_err(|e| match e {
                    io_kit_sys::ret::kIOReturnNoDevice => {
                        Error::new_os(ErrorKind::Disconnected, "device disconnected", e)
                    }
                    _ => Error::new_os(ErrorKind::Other, "failed to clear halt on endpoint", e),
                })
        })
    }
}

impl Drop for MacEndpoint {
    fn drop(&mut self) {
        if !self.pending.is_empty() {
            debug!(
                "Dropping endpoint {:02x} with {} pending transfers",
                self.inner.address,
                self.pending.len()
            );
            self.cancel_all();
        }
    }
}

impl AsRef<Notify> for EndpointInner {
    fn as_ref(&self) -> &Notify {
        &self.notify
    }
}

impl Drop for EndpointInner {
    fn drop(&mut self) {
        let mut state = self.interface.state.lock().unwrap();
        state.endpoints_used.clear(self.address);
    }
}

extern "C" fn transfer_callback(refcon: *mut c_void, result: IOReturn, len: *mut c_void) {
    let len = len as u32;
    let transfer: *mut TransferData = refcon.cast();
    debug!("Completion for transfer {transfer:?}, status={result:x}, len={len}");

    unsafe {
        (*transfer).actual_len = len;
        (*transfer).status = result;
        notify_completion::<TransferData>(transfer)
    }
}

extern "C" fn iso_transfer_callback(refcon: *mut c_void, result: IOReturn, _frames: *mut c_void) {
    let transfer: *mut TransferData = refcon.cast();
    debug!("Completion for isochronous transfer {transfer:?}, status={result:x}");

    unsafe {
        (*transfer).status = result;
        notify_completion::<TransferData>(transfer)
    }
}
