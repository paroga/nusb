use wasm_bindgen_futures::{
    js_sys::{Array, Number, Uint8Array},
    wasm_bindgen::{JsCast, JsValue},
};
use web_sys::{
    UsbDevice, UsbIsochronousInTransferPacket, UsbIsochronousInTransferResult,
    UsbIsochronousOutTransferPacket, UsbIsochronousOutTransferResult,
};

use crate::transfer::{Direction, IsoBuffer, IsoCompletion, TransferError};

use super::{device::Pending, webusb_status_to_nusb_transfer_error};

pub(super) fn submit_iso(device: &UsbDevice, address: u8, buffer: IsoBuffer) -> Pending {
    let IsoBuffer { data, packets, .. } = buffer;
    let direction = Direction::from_address(address);
    let endpoint_number = address & 0x7f;
    let js_lens: Vec<Number> = packets
        .iter()
        .map(|p| Number::from(p.requested_len))
        .collect();

    let promise = match direction {
        Direction::In => Ok(device
            .isochronous_transfer_in(endpoint_number, &js_lens)
            .unchecked_into()),
        Direction::Out => {
            let array = Uint8Array::from(&data[..]);
            device
                .isochronous_transfer_out_with_buffer_source(
                    endpoint_number,
                    array.unchecked_ref(),
                    &js_lens,
                )
                .map(|p| p.unchecked_into())
        }
    };

    let mut transfer = Pending::new(promise, data, direction);
    transfer.packets = packets;
    transfer
}

pub(super) fn complete_iso(
    transfer: Pending,
    result: Result<JsValue, TransferError>,
) -> IsoCompletion {
    let Pending {
        mut buffer,
        direction,
        mut packets,
        ..
    } = transfer;
    let status = result.as_ref().map(|_| ()).map_err(|e| *e);
    let results: Option<Array> = result.ok().map(|result| match direction {
        Direction::In => result
            .unchecked_into::<UsbIsochronousInTransferResult>()
            .packets()
            .unchecked_into(),
        Direction::Out => result
            .unchecked_into::<UsbIsochronousOutTransferResult>()
            .packets()
            .unchecked_into(),
    });

    let mut start = 0;
    for (i, p) in packets.iter_mut().enumerate() {
        let len = p.requested_len as usize;
        let result = results
            .as_ref()
            .filter(|results| i < results.length() as usize)
            .map(|results| results.get(i as u32));

        (p.actual_len, p.status) = match (result, direction) {
            // The browser must return as many packets as requested.
            (None, _) => (0, status.and(Err(TransferError::Fault))),
            (Some(result), Direction::In) => {
                let packet: UsbIsochronousInTransferPacket = result.unchecked_into();
                let data = packet.data().map_or(Uint8Array::new_with_length(0), |d| {
                    Uint8Array::new_with_byte_offset_and_length(
                        &d.buffer(),
                        d.byte_offset() as u32,
                        d.byte_length() as u32,
                    )
                });
                let actual_len = data.length() as usize;
                if actual_len <= len {
                    data.copy_to(&mut buffer[start..start + actual_len]);
                    let status = webusb_status_to_nusb_transfer_error(packet.status());
                    (actual_len as u32, status)
                } else {
                    (0, Err(TransferError::Fault))
                }
            }
            (Some(result), Direction::Out) => {
                let packet: UsbIsochronousOutTransferPacket = result.unchecked_into();
                (
                    packet.bytes_written(),
                    webusb_status_to_nusb_transfer_error(packet.status()),
                )
            }
        };
        start += len;
    }

    IsoCompletion {
        buffer: IsoBuffer::from_transfer(buffer, packets),
        status,
    }
}
