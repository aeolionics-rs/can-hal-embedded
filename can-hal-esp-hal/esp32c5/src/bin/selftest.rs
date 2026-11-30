// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Self-test of can-hal-esp-hal's CAN FD backend on an ESP32-C5, with no bus and
//! no transceiver: TX and RX on one pin (GPIO4, open drain with its pull-up)
//! make a bus of one node, and loopback self-test takes a frame as sent
//! without an acknowledgement and routes it back into the receive buffer.
//! Once a second it hands over a burst, classic and FD with bit-rate
//! switching, more frames than one buffer holds, and prints the events that
//! follow: the reports in the order handed over, among the frames received.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{CanFdFrame, CanFrame, CanId, ConfirmedTransmit, Frame, ReceiveEvents, Statistics};
use can_hal_esp_hal::canfd::{Can, Options, State};
use can_hal_esp_hal_c5::EspClock;
use esp_backtrace as _;
use esp_hal::canfd::{CanFd, Config, Mode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_can() {
    STATE.on_interrupt();
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // SAFETY: the pin's two halves, RX reading and TX driving, have one user
    // each, the controller.
    let (rx, tx) = unsafe { peripherals.GPIO4.split() };
    let config = Config::default().with_mode(Mode::LoopbackSelfTest).with_no_transceiver(true);
    let can = CanFd::new(peripherals.TWAI0, config).expect("the configuration fits").with_rx(rx).with_tx(tx);
    let mut can = Can::new(can, &STATE, on_can, Options::default()).expect("the channel starts");
    let capacity = ConfirmedTransmit::<Frame>::capacity(&can);
    println!("can-hal-esp-hal self-test, ESP32-C5 CAN FD, capacity {capacity}");

    let classic = CanId::new_standard(0x123).expect("a standard id");
    let fd = CanId::new_extended(0x1234_5678).expect("an extended id");
    let payload: [u8; 64] = core::array::from_fn(|i| u8::try_from(i).unwrap_or(0));
    let mut round: u32 = 0;
    loop {
        // One more than the controller holds, so the last is refused Full.
        for index in 0..=capacity {
            let frame = if index % 2 == 0 {
                Frame::Can(CanFrame::new(classic, &round.to_le_bytes()).expect("a classic frame"))
            } else {
                Frame::Fd(CanFdFrame::new(fd, &payload[..16 * (index % 4 + 1)], true, false).expect("an FD frame"))
            };
            match can.try_transmit(&frame) {
                Ok(transmit) => println!("handed over {transmit:?}"),
                Err(error) => println!("not handed over: {error:?}"),
            }
        }
        while let Some(event) = can.receive_event_timeout(Duration::from_secs(1)).expect("events") {
            println!("{event:?}");
        }
        if round % 10 == 9 {
            println!("{:?}", can.statistics().expect("statistics"));
        }
        round = round.wrapping_add(1);
    }
}
