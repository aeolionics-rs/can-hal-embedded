// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Self-test of can-hal-esp-hal's TWAI backend on an ESP32-S3, with no bus and
//! no transceiver: TX and RX on one pin (open drain with its pull-up) make a
//! bus of one node, and the controller's self-test mode takes a frame as sent
//! without an acknowledgement, receiving it back by self reception. Once a
//! second it hands over a frame and prints the events that follow: the frame
//! received and its report, both stamped with the same time (the frame
//! received comes first on the S3; either order is right for a node hearing
//! itself).
//!
//! The pin is GPIO4, or `ESP_TWAI_SELFTEST_PIN` at build time
//! ([`SELFTEST_PIN`]): 7 on an `AtomS3` Lite, where GPIO4 carries no frame.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{CanFrame, CanId, ConfirmedTransmit, ReceiveEvents, Statistics};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_s3::{EspClock, SELFTEST_PIN};
use esp_backtrace as _;
use esp_hal::gpio::AnyPin;
use esp_hal::twai::{BaudRate, TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

static STATE: State<EspClock, 16> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // SAFETY: nothing else in this program uses the pin, and its two halves,
    // RX reading and TX driving, have one user each, the controller.
    let (rx, tx) = unsafe { AnyPin::steal(SELFTEST_PIN).split() };
    let config = TwaiConfiguration::new_no_transceiver(peripherals.TWAI0, rx, tx, BaudRate::B500K, TwaiMode::SelfTest);
    let mut can = Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default().with_self_reception(true)).expect("the channel starts");
    println!("can-hal-esp-hal self-test, ESP32-S3 TWAI on GPIO{SELFTEST_PIN}, capacity {}", can.capacity());

    let id = CanId::new_standard(0x123).expect("a standard id");
    let mut count: u32 = 0;
    loop {
        let frame = CanFrame::new(id, &count.to_le_bytes()).expect("a classic frame");
        match can.try_transmit(&frame) {
            Ok(transmit) => println!("handed over {transmit:?}"),
            Err(error) => println!("not handed over: {error:?}"),
        }
        while let Some(event) = can.receive_event_timeout(Duration::from_secs(1)).expect("events") {
            println!("{event:?}");
        }
        if count % 10 == 9 {
            println!("{:?}", can.statistics().expect("statistics"));
        }
        count = count.wrapping_add(1);
    }
}
