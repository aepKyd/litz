//! What a chip adapter does with a board's network and LED wiring. These reach
//! into the machine's bus, so they live inside the crate.

use std::cell::RefCell;
use std::rc::Rc;

use esp_soc::net::VirtualNet;
use litz_board::{Board, FlatBoard};
use litz_catalog::Registry;
use litz_diagram::Circuit;

use crate::backend::{C3, S31};

const MAC: [u8; 6] = [0x24, 0x0a, 0xc4, 0x00, 0x00, 0x01];
const EPOCH: u64 = 1_798_192_500;

fn board(json: &str) -> Board {
    let circuit = Circuit::from_json(json).unwrap();
    let flat = FlatBoard::build(&circuit, &Registry::builtin()).unwrap();
    Board::new(flat).unwrap()
}

fn network() -> crate::NetworkConfig {
    let board = board(
        r#"{"version":1,"parts":[
            {"id":"esp","type":"board-esp32-c3-devkitm-1","attrs":{}},
            {"id":"ap","type":"litz-wifi-router","attrs":{"epoch":"1798192500"}}
        ],"connections":[]}"#,
    );
    board.network().unwrap().clone()
}

/// Send an SNTP request from the guest's side and read the reply's seconds.
fn sntp_seconds(net: &mut VirtualNet) -> u64 {
    let mut frame = vec![0u8; 14 + 20 + 8 + 48];
    frame[6..12].copy_from_slice(&MAC);
    frame[12..14].copy_from_slice(&[0x08, 0x00]);
    let ip = &mut frame[14..];
    ip[0] = 0x45;
    ip[2..4].copy_from_slice(&(20u16 + 8 + 48).to_be_bytes());
    ip[9] = 17;
    ip[12..16].copy_from_slice(&crate::router::GUEST_IP);
    ip[16..20].copy_from_slice(&litz_net::HOST_IP);
    ip[20..22].copy_from_slice(&40_000u16.to_be_bytes());
    ip[22..24].copy_from_slice(&123u16.to_be_bytes());
    ip[24..26].copy_from_slice(&(8u16 + 48).to_be_bytes());
    ip[28] = 0x23;
    let frames = net.handle(&frame, 0);
    let reply = frames.first().expect("an SNTP reply");
    let transmit = u32::from_be_bytes(reply[14 + 20 + 8 + 40..][..4].try_into().unwrap());
    u64::from(transmit) - 2_208_988_800
}

#[test]
fn an_attached_network_answers_sntp_with_its_epoch() {
    let mut chip = C3::new(MAC, 4 << 20);
    chip.attach_network(&network()).unwrap();
    let net = chip.machine_mut().bus.periph.wifi.link.net_mut().unwrap();
    assert_eq!(sntp_seconds(net), EPOCH);
}

#[test]
fn a_network_attaches_to_the_esp32s31() {
    let mut chip = S31::new(MAC, 4 << 20);
    chip.attach_network(&network()).unwrap();
    let net = chip
        .machine_mut()
        .bus
        .inner
        .wifi_mac
        .link
        .net_mut()
        .unwrap();
    assert_eq!(sntp_seconds(net), EPOCH);
}

#[test]
fn an_rmt_frame_from_the_chip_reaches_the_leds() {
    let board = Rc::new(RefCell::new(board(
        r#"{"version":1,"parts":[
            {"id":"esp","type":"board-esp32-c3-devkitm-1","attrs":{}},
            {"id":"a","type":"litz-neopixel","attrs":{}}
        ],"connections":[["esp:GPIO4","a:DIN","",[]]]}"#,
    )));
    let mut chip = C3::new(MAC, 4 << 20).with_shared_board(Rc::clone(&board), 0);
    let bits: Vec<bool> = (0..24).map(|bit| bit % 8 == 7).collect();
    chip.machine_mut().bus.board.rmt_frame(4, &bits);
    assert_eq!(board.borrow().led_colors("a"), Some(&[(1, 1, 1)][..]));
}
