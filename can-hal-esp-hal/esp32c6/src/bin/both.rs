// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Both of the ESP32-C6's controllers at once: [`ON_BUS`] on a live bus at
//! 250 kbit/s through the transceiver on the `NanoC6`'s Grove port, in normal
//! mode, and the other self-testing on a pin of its own (no transceiver,
//! self reception). Each sends a frame every 100 ms, the one on the bus a
//! proprietary frame (`1CFFF1D0`, which another device has to acknowledge),
//! the other `0x7D1`; every five seconds each says what it heard and what
//! became of its frames. Each should report each of its own frames sent, the
//! one on the bus should hear the bus and never the other's frames, and the
//! other should hear its own frames only.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents, Statistics};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_c6::{BAUD_250K, BUS_RX, BUS_TX, EspClock, ON_BUS, SELF_TEST_PINS, bus_pins, other, self_test_pin};
use esp_backtrace as _;
use esp_hal::time::Instant;
use esp_hal::twai::{TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

static BUS: State<EspClock, 32> = State::new();
static SELF: State<EspClock, 16> = State::new();

#[esp_hal::handler]
fn on_bus() {
    BUS.on_interrupt();
}

#[esp_hal::handler]
fn on_self() {
    SELF.on_interrupt();
}

/// What a channel heard and what became of its frames.
#[derive(Debug, Default)]
struct Tally {
    handed: u32,
    sent: u32,
    not_sent: u32,
    heard_own_id: u32,
    heard_others: u32,
}

/// Takes in what `can` has, counting it against `own`.
fn take(can: &mut Can<EspClock, 32>, own: CanId, tally: &mut Tally) {
    while let Some(event) = can.try_receive_event().expect("events") {
        match event {
            Event::Received(received) if received.frame().id() == own => tally.heard_own_id += 1,
            Event::Received(_) => tally.heard_others += 1,
            Event::Transmitted { outcome: Outcome::Sent(_), .. } => tally.sent += 1,
            Event::Transmitted { .. } => tally.not_sent += 1,
            Event::BusStateChanged(state) => println!("bus state: {state:?}"),
            other => println!("  {other:?}"),
        }
    }
}

/// As [`take`], for the self-testing channel.
fn take_self(can: &mut Can<EspClock, 16>, own: CanId, tally: &mut Tally) {
    while let Some(event) = can.try_receive_event().expect("events") {
        match event {
            Event::Received(received) if received.frame().id() == own => tally.heard_own_id += 1,
            Event::Received(_) => tally.heard_others += 1,
            Event::Transmitted { outcome: Outcome::Sent(_), .. } => tally.sent += 1,
            Event::Transmitted { .. } => tally.not_sent += 1,
            Event::BusStateChanged(state) => println!("self-test bus state: {state:?}"),
            other => println!("  {other:?}"),
        }
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let off_bus = other(ON_BUS);
    // SAFETY: nothing else uses the transceiver's pins, or the self-test pin,
    // whose two halves have one user each, its controller.
    let (rx, tx) = unsafe { bus_pins() };
    let (self_rx, self_tx) = unsafe { self_test_pin(SELF_TEST_PINS[0]).split() };
    let (bus_config, self_config) = match ON_BUS {
        Controller::Twai1 => (
            TwaiConfiguration::new(peripherals.TWAI1, rx, tx, BAUD_250K, TwaiMode::Normal),
            TwaiConfiguration::new_no_transceiver(peripherals.TWAI0, self_rx, self_tx, BAUD_250K, TwaiMode::SelfTest),
        ),
        _ => (
            TwaiConfiguration::new(peripherals.TWAI0, rx, tx, BAUD_250K, TwaiMode::Normal),
            TwaiConfiguration::new_no_transceiver(peripherals.TWAI1, self_rx, self_tx, BAUD_250K, TwaiMode::SelfTest),
        ),
    };
    let mut bus = Can::new(bus_config, ON_BUS, &BUS, on_bus, Options::default()).expect("the bus channel starts");
    let mut own = Can::new(self_config, off_bus, &SELF, on_self, Options::default().with_self_reception(true)).expect("the self-test channel starts");
    println!("can-hal-esp-hal both, ESP32-C6: {ON_BUS:?} on the bus (TX GPIO{BUS_TX}, RX GPIO{BUS_RX}), {off_bus:?} self-testing on GPIO{}", SELF_TEST_PINS[0]);

    let bus_id = CanId::new_extended(0x1CFF_F1D0).expect("a 29-bit identifier");
    let self_id = CanId::new_standard(0x7D1).expect("an 11-bit identifier");
    let (mut on, mut off) = (Tally::default(), Tally::default());
    let mut count: u32 = 0;
    let mut next = Instant::now();
    let mut report = Instant::now() + esp_hal::time::Duration::from_secs(5);
    loop {
        if Instant::now() >= next {
            next += esp_hal::time::Duration::from_millis(100);
            let data = count.to_le_bytes();
            if bus.try_transmit(&CanFrame::new(bus_id, &data).expect("4 bytes")).is_ok() {
                on.handed += 1;
            }
            if own.try_transmit(&CanFrame::new(self_id, &data).expect("4 bytes")).is_ok() {
                off.handed += 1;
            }
            count = count.wrapping_add(1);
        }
        take(&mut bus, self_id, &mut on);
        take_self(&mut own, self_id, &mut off);
        if Instant::now() >= report {
            report += esp_hal::time::Duration::from_secs(5);
            let good = on.heard_own_id == 0 && off.heard_others == 0 && on.not_sent == 0 && off.not_sent == 0;
            println!("{} on the bus {on:?}; self-test {off:?}", if good { "ok:" } else { "FAILED:" });
            println!("  bus {:?}", bus.statistics().expect("statistics"));
            println!("  self-test {:?}", own.statistics().expect("statistics"));
        }
        let _ = Duration::ZERO;
    }
}
