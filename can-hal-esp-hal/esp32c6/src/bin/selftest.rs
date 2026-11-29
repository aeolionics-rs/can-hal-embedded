// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Self-test of can-hal-esp-hal's TWAI backend on both of the ESP32-C6's
//! controllers at once, with no bus and no transceiver: each with TX and RX on
//! a pin of its own (GPIO5 and GPIO6, open drain with their pull-ups), a bus of
//! one node, in self-test mode, so each takes its frames as sent without an
//! acknowledgement and receives them back by self reception.
//!
//! Once a second each hands over a frame of its own identifier and prints what
//! follows; each should hear only its own frames, and report only its own.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, ReceiveEvents, Statistics};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_c6::{EspClock, SELF_TEST_PINS, self_test_pin};
use esp_backtrace as _;
use esp_hal::twai::{BaudRate, TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

static STATE_0: State<EspClock, 16> = State::new();
static STATE_1: State<EspClock, 16> = State::new();

#[esp_hal::handler]
fn on_twai0() {
    STATE_0.on_interrupt();
}

#[esp_hal::handler]
fn on_twai1() {
    STATE_1.on_interrupt();
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let options = Options::default().with_self_reception(true);
    // SAFETY: each pin's two halves, RX reading and TX driving, have one user
    // each, its controller, and nothing else uses the pins.
    let (rx0, tx0) = unsafe { self_test_pin(SELF_TEST_PINS[0]).split() };
    let (rx1, tx1) = unsafe { self_test_pin(SELF_TEST_PINS[1]).split() };
    let config0 = TwaiConfiguration::new_no_transceiver(peripherals.TWAI0, rx0, tx0, BaudRate::B500K, TwaiMode::SelfTest);
    let config1 = TwaiConfiguration::new_no_transceiver(peripherals.TWAI1, rx1, tx1, BaudRate::B500K, TwaiMode::SelfTest);
    let mut can0 = Can::new(config0, Controller::Twai0, &STATE_0, on_twai0, options).expect("TWAI0 starts");
    let mut can1 = Can::new(config1, Controller::Twai1, &STATE_1, on_twai1, options).expect("TWAI1 starts");
    println!("can-hal-esp-hal self-test, ESP32-C6, both TWAI controllers: GPIO{} and GPIO{}", SELF_TEST_PINS[0], SELF_TEST_PINS[1]);

    let ids = [CanId::new_standard(0x120).expect("a standard id"), CanId::new_standard(0x121).expect("a standard id")];
    let mut count: u32 = 0;
    let (mut own, mut foreign) = ([0u32; 2], [0u32; 2]);
    loop {
        for (index, can) in [&mut can0, &mut can1].into_iter().enumerate() {
            let frame = CanFrame::new(ids[index], &count.to_le_bytes()).expect("a classic frame");
            if let Err(error) = can.try_transmit(&frame) {
                println!("TWAI{index}: not handed over: {error:?}");
            }
            while let Some(event) = can.receive_event_timeout(Duration::from_millis(200)).expect("events") {
                match &event {
                    Event::Received(received) if received.frame().id() == ids[index] => own[index] += 1,
                    Event::Received(_) => foreign[index] += 1,
                    _ => {}
                }
                println!("TWAI{index}: {event:?}");
            }
        }
        if count % 10 == 9 {
            println!("heard own {own:?}, the other's {foreign:?}");
            println!("TWAI0 {:?}", can0.statistics().expect("statistics"));
            println!("TWAI1 {:?}", can1.statistics().expect("statistics"));
        }
        count = count.wrapping_add(1);
    }
}
