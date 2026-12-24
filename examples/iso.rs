//! Receive from an isochronous IN endpoint.
//!
//! This does not implement the protocol of any device class, so the device must send data without
//! further setup when the alternate setting is selected.

use std::{env, time::Duration};

use nusb::{
    transfer::{In, Isochronous},
    MaybeFuture,
};

const PACKETS_PER_TRANSFER: usize = 32;
const TRANSFERS: usize = 8;

fn parse_hex(s: &str) -> u16 {
    u16::from_str_radix(s.trim_start_matches("0x"), 16).expect("invalid hex number")
}

fn main() {
    env_logger::init();

    let args: Vec<String> = env::args().skip(1).collect();
    let [vid, pid, interface, alt_setting, endpoint] = &args[..] else {
        eprintln!("usage: iso <vid> <pid> <interface> <alt setting> <endpoint address>");
        eprintln!("with vid, pid and endpoint address in hex");
        return;
    };
    let (vid, pid, endpoint) = (parse_hex(vid), parse_hex(pid), parse_hex(endpoint) as u8);

    let di = nusb::list_devices()
        .wait()
        .unwrap()
        .find(|d| d.vendor_id() == vid && d.product_id() == pid)
        .expect("device should be connected");
    let device = di.open().wait().unwrap();
    let interface = device
        .detach_and_claim_interface(interface.parse().unwrap())
        .wait()
        .unwrap();
    interface
        .set_alt_setting(alt_setting.parse().unwrap())
        .wait()
        .unwrap();

    let packet_len = interface
        .descriptor()
        .unwrap()
        .endpoints()
        .find(|e| e.address() == endpoint)
        .expect("endpoint should be in the alternate setting")
        .max_bytes_per_interval();
    let mut ep = interface.endpoint::<Isochronous, In>(endpoint).unwrap();

    while ep.pending() < TRANSFERS {
        let buffer = ep.allocate(PACKETS_PER_TRANSFER, packet_len);
        ep.submit(buffer);
    }

    loop {
        let Some(completion) = ep.wait_next_complete(Duration::from_secs(1)) else {
            println!("timeout");
            break;
        };
        if let Err(e) = completion.status {
            println!("transfer failed: {e}");
            break;
        }
        let packets = completion.buffer.packets();
        let bytes: usize = packets.flatten().map(|data| data.len()).sum();
        let errors = completion.buffer.packets().filter(|p| p.is_err()).count();
        println!("{bytes} bytes, {errors} failed packets");
        ep.submit(completion.buffer);
    }
}
