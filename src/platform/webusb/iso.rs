use wasm_bindgen_futures::{
    js_sys::{Array, DataView, Number, Uint8Array},
    wasm_bindgen::{JsCast, JsValue},
};
use web_sys::{
    UsbDevice, UsbIsochronousInTransferPacket, UsbIsochronousInTransferResult,
    UsbIsochronousOutTransferPacket, UsbIsochronousOutTransferResult,
};

use crate::transfer::{iso::IsoPacket, Direction, IsoBuffer, IsoCompletion, TransferError};

use super::{device::Pending, webusb_status_to_nusb_transfer_error};

/// The packet lengths of the last transfer as JS numbers, as they are usually the same.
#[derive(Default)]
pub(super) struct PacketLens {
    lens: Vec<u32>,
    js_lens: Vec<Number>,
}

impl PacketLens {
    fn update(&mut self, packets: &[IsoPacket]) -> &[Number] {
        let lens = packets.iter().map(|p| p.requested_len);
        if !lens.clone().eq(self.lens.iter().copied()) {
            self.lens.clear();
            self.lens.extend(lens.clone());
            self.js_lens.clear();
            self.js_lens.extend(lens.map(Number::from));
        }
        &self.js_lens
    }
}

pub(super) fn submit_iso(
    device: &UsbDevice,
    address: u8,
    buffer: IsoBuffer,
    lens: &mut PacketLens,
) -> Pending {
    let IsoBuffer { data, packets, .. } = buffer;
    let direction = Direction::from_address(address);
    let endpoint_number = address & 0x7f;
    let js_lens = lens.update(&packets);

    let promise = match direction {
        Direction::In => Ok(device
            .isochronous_transfer_in(endpoint_number, js_lens)
            .unchecked_into()),
        Direction::Out => {
            let array = Uint8Array::from(&data[..]);
            device
                .isochronous_transfer_out_with_buffer_source(
                    endpoint_number,
                    array.unchecked_ref(),
                    js_lens,
                )
                .map(|p| p.unchecked_into())
        }
    };

    let mut transfer = Pending::new(promise, data, direction);
    transfer.packets = packets;
    transfer
}

fn data_view_to_array(data: &DataView) -> Uint8Array {
    Uint8Array::new_with_byte_offset_and_length(
        &data.buffer(),
        data.byte_offset() as u32,
        data.byte_length() as u32,
    )
}

/// Copy the data of all packets into `buffer` at once.
///
/// Returns the offset of the first packet in the `ArrayBuffer` they share.
fn copy_all(result: &UsbIsochronousInTransferResult, buffer: &mut [u8]) -> Option<usize> {
    let data = result
        .data()
        .filter(|data| data.byte_length() <= buffer.len())?;
    data_view_to_array(&data).copy_to(&mut buffer[..data.byte_length()]);
    Some(data.byte_offset())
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
    let mut copied_from = None;
    let results: Option<Array> = result.ok().map(|result| match direction {
        Direction::In => {
            let result: UsbIsochronousInTransferResult = result.unchecked_into();
            copied_from = copy_all(&result, &mut buffer);
            result.packets().unchecked_into()
        }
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
                let data = packet.data();
                let actual_len = data.as_ref().map_or(0, |d| d.byte_length());
                if actual_len <= len {
                    // Already copied, unless the browser placed the packets differently.
                    if let Some(data) = data.filter(|d| {
                        copied_from.is_none_or(|offset| d.byte_offset() != offset + start)
                    }) {
                        data_view_to_array(&data).copy_to(&mut buffer[start..start + actual_len]);
                    }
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
            return Promise.resolve({ data: new DataView(b), packets: [
                { status: 'ok', data: new DataView(b, 0, 3) },
                { status: 'stall' },
                { status: 'ok', data: new DataView(b, 8, 4) },
                { status: 'ok', data: new DataView(b, 0, 5) },
            ]});",
        );
        let mut buffer = iso_buffer(4, 4);
        let mut lens = PacketLens::default();
        // Also when reusing the buffer
        for _ in 0..2 {
            let pending = submit_iso(&device, 0x81, buffer, &mut lens);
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
    async fn iso_in_other_layouts() {
        // Without gaps, not starting with the buffer, and without the data of all packets
        for (data, first, second) in [
            ("new DataView(b, 0, 5)", 0, 3),
            ("new DataView(b, 1)", 1, 4),
            ("null", 0, 4),
        ] {
            let device = device(
                "isochronousTransferIn",
                "",
                &format!(
                    "const b = new Uint8Array([1, 2, 3, 4, 5, 6, 7, 8, 9]).buffer;
                    return Promise.resolve({{ data: {data}, packets: [
                        {{ status: 'ok', data: new DataView(b, {first}, 3) }},
                        {{ status: 'ok', data: new DataView(b, {second}, 2) }},
                    ]}});"
                ),
            );
            let c = complete(submit_iso(
                &device,
                0x81,
                iso_buffer(2, 4),
                &mut PacketLens::default(),
            ))
            .await;
            let expected = [first..first + 3, second..second + 2];
            for (p, bytes) in c.buffer.packets().zip(expected) {
                assert!(p.unwrap().iter().copied().eq(bytes.map(|i| i + 1)));
            }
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
        let pending = submit_iso(&device, 0x01, buffer, &mut PacketLens::default());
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
        let pending = submit_iso(
            &rejected,
            0x81,
            iso_buffer(2, 4),
            &mut PacketLens::default(),
        );
        let c = complete(pending).await;
        assert_eq!(c.status, Err(TransferError::Disconnected));
        assert!(c
            .buffer
            .packets()
            .all(|p| p == Err(TransferError::Disconnected)));

        let throws = device("isochronousTransferOut", "", "throw new TypeError();");
        let pending = submit_iso(&throws, 0x01, iso_buffer(2, 4), &mut PacketLens::default());
        let c = complete(pending).await;
        assert_eq!(c.status, Err(TransferError::Fault));
        assert!(c.buffer.packets().all(|p| p == Err(TransferError::Fault)));
    }

    #[wasm_bindgen_test]
    fn packet_lens() {
        let mut lens = PacketLens::default();
        let mut buffer = iso_buffer(4, 4);
        for expected in [&[4, 4, 4, 4][..], &[4, 4, 4, 4], &[4, 3, 4], &[4, 3]] {
            buffer.set_packet_lens(expected.iter().copied());
            let js_lens = lens.update(&buffer.packets);
            assert!(js_lens
                .iter()
                .map(|n| n.value_of() as usize)
                .eq(expected.iter().copied()));
        }
    }
}
