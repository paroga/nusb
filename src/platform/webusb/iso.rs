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

#[cfg(test)]
mod tests {
    use std::future::poll_fn;

    use wasm_bindgen_futures::js_sys::{Function, Object, Reflect};
    use wasm_bindgen_test::wasm_bindgen_test;

    use super::*;
    use crate::transfer::Buffer;

    /// Create a mock `UsbDevice` with a method of the given body.
    fn device(method: &str, args: &str, body: &str) -> UsbDevice {
        let device = Object::new();
        let function = Function::new_with_args(args, body);
        Reflect::set(&device, &JsValue::from_str(method), &function).unwrap();
        device.unchecked_into()
    }

    fn iso_buffer(packets: usize, packet_len: usize) -> IsoBuffer {
        IsoBuffer::new(Buffer::new(packets * packet_len), packets, packet_len)
    }

    async fn complete(mut pending: Pending) -> IsoCompletion {
        let result = poll_fn(|cx| pending.poll(cx)).await;
        complete_iso(pending, result)
    }

    #[wasm_bindgen_test]
    async fn iso_in() {
        // The data of all packets is in one `ArrayBuffer`, as in Chromium.
        let device = device(
            "isochronousTransferIn",
            "ep, lens",
            "if (ep != 1 || lens.join() != '4,4,4,4') throw new Error();
            const b = new Uint8Array([1, 2, 3, 0, 0, 0, 0, 0, 9, 8, 7, 6]).buffer;
            return Promise.resolve({ packets: [
                { status: 'ok', data: new DataView(b, 0, 3) },
                { status: 'stall' },
                { status: 'ok', data: new DataView(b, 8, 4) },
                { status: 'ok', data: new DataView(b, 0, 5) },
            ]});",
        );
        let mut buffer = iso_buffer(4, 4);
        // Also when reusing the buffer
        for _ in 0..2 {
            let pending = submit_iso(&device, 0x81, buffer);
            let c = complete(pending).await;
            assert_eq!(c.status, Ok(()));
            assert_eq!(
                c.buffer.packets().collect::<Vec<_>>(),
                [
                    Ok(&[1, 2, 3][..]),
                    Err(TransferError::Stall),
                    Ok(&[9, 8, 7, 6][..]),
                    Err(TransferError::Fault), // too long
                ]
            );
            buffer = c.buffer;
        }
    }

    #[wasm_bindgen_test]
    async fn iso_out() {
        let device = device(
            "isochronousTransferOut",
            "ep, data, lens",
            "if (ep != 1 || data.join() != '1,2,3' || lens.join() != '2,0,1') throw new Error();
            return Promise.resolve({ packets: [
                { status: 'ok', bytesWritten: 2 },
                { status: 'ok', bytesWritten: 0 },
            ]});",
        );
        let mut buffer = iso_buffer(1, 4);
        buffer.set_packet_lens([2, 0, 1]);
        for (p, data) in buffer.packets_mut().zip([&[1, 2][..], &[], &[3]]) {
            p.copy_from_slice(data);
        }
        let pending = submit_iso(&device, 0x01, buffer);
        let c = complete(pending).await;
        assert_eq!(c.status, Ok(()));
        assert_eq!(
            c.buffer.packets().collect::<Vec<_>>(),
            [
                Ok(&[1, 2][..]),
                Ok(&[][..]),
                Err(TransferError::Fault) // missing
            ]
        );
    }

    #[wasm_bindgen_test]
    async fn iso_errors() {
        let rejected = device(
            "isochronousTransferIn",
            "",
            "return Promise.reject(new DOMException('', 'NetworkError'));",
        );
        let pending = submit_iso(&rejected, 0x81, iso_buffer(2, 4));
        let c = complete(pending).await;
        assert_eq!(c.status, Err(TransferError::Disconnected));
        assert!(c
            .buffer
            .packets()
            .all(|p| p == Err(TransferError::Disconnected)));

        let throws = device("isochronousTransferOut", "", "throw new TypeError();");
        let pending = submit_iso(&throws, 0x01, iso_buffer(2, 4));
        let c = complete(pending).await;
        assert_eq!(c.status, Err(TransferError::Fault));
        assert!(c.buffer.packets().all(|p| p == Err(TransferError::Fault)));
    }
}
