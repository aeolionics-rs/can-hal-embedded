// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks what the TWAI channel reports of frames it was asked to abort, on
//! a bus another device keeps busy with frames of higher priority
//! (`cangen can0 -g 0 -i -e -I 1CFFF0FD -L 8 -D r`), at 250 kbit/s through a
//! transceiver on the `NanoC6`'s Grove port ([`BUS_TX`], [`BUS_RX`]), on
//! controller [`ON_BUS`]. A
//! capture of the bus (`candump can0,1CFFF100:1FFFFF00`) says which of its
//! frames went: each carries its round in its first four bytes. Three cases,
//! in turn:
//!
//! - `A`: handed over while another frame is on the wire, and aborted at
//!   once, before it starts. None should go, and each should be reported
//!   `Aborted(Confirmed)`.
//! - `B`: aborted as soon as the controller says it is transmitting
//!   (arbitration included). Most go, some lose arbitration and don't: each
//!   should be reported `Aborted(Unconfirmed)`.
//! - `C`: not aborted, the control: each sent and reported `Sent`.
//!
//! One line per round, then each case's reports.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{Abort, CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_c6::{BAUD_250K, BUS_RX, BUS_TX, EspClock, ON_BUS, bus_pins};
use esp_backtrace as _;
use esp_hal::peripherals::{TWAI0, TWAI1};
use esp_hal::time::Instant;
use esp_hal::twai::{TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

const BASE_ID: u32 = 0x1CFF_F100;
const ROUNDS_EACH: u32 = 100;
/// How long after hearing a frame the next is surely on the wire.
const INTO_THE_NEXT: esp_hal::time::Duration = esp_hal::time::Duration::from_micros(150);
/// How long case `B` waits for its frame to start.
const START_WITHIN: esp_hal::time::Duration = esp_hal::time::Duration::from_millis(20);
/// How long to wait for a frame's report.
const WAIT: Duration = Duration::from_secs(2);
const REPORTS: [&str; 4] = ["Sent", "Aborted(Confirmed)", "Aborted(Unconfirmed)", "Failed"];

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

fn transmitting() -> bool {
    // The status register's transmitting bit (the C6's PAC calls it
    // `transmit`).
    let status = match ON_BUS {
        Controller::Twai1 => TWAI1::regs().status().read().bits(),
        _ => TWAI0::regs().status().read().bits(),
    };
    status & (1 << 5) != 0
}

fn wait_until(deadline: Instant, mut done: impl FnMut() -> bool) {
    while !done() && Instant::now() < deadline {
        core::hint::spin_loop();
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // SAFETY: nothing else uses the transceiver's pins.
    let (rx, tx) = unsafe { bus_pins() };
    let config = match ON_BUS {
        Controller::Twai1 => TwaiConfiguration::new(peripherals.TWAI1, rx, tx, BAUD_250K, TwaiMode::Normal),
        _ => TwaiConfiguration::new(peripherals.TWAI0, rx, tx, BAUD_250K, TwaiMode::Normal),
    };
    let mut can = Can::new(config, ON_BUS, &STATE, on_twai, Options::default()).expect("the channel starts");
    println!("can-hal-esp-hal abort, ESP32-C6 {ON_BUS:?}: normal mode, 250 kbit/s, TX GPIO{BUS_TX}, RX GPIO{BUS_RX}, ids {BASE_ID:08X} + A0/B0/C0");
    // Per case, how many of each report.
    let mut seen = [[0u32; REPORTS.len()]; 3];
    for round in 0..3 * ROUNDS_EACH {
        let case = (round % 3) as usize;
        // Hear a frame: the bus is in use.
        while !matches!(can.receive_event_timeout(Duration::from_secs(1)).expect("events"), Some(Event::Received(_))) {}
        let heard = Instant::now();
        wait_until(heard + INTO_THE_NEXT, || false);
        let id = CanId::new_extended(BASE_ID | (0xA0 + 0x10 * (round % 3))).expect("a 29-bit identifier");
        let frame = CanFrame::new(id, &round.to_le_bytes()).expect("4 bytes");
        let handed = can.try_transmit(&frame).expect("room for one");
        match case {
            0 => can.abort(handed).expect("abort"),
            1 => {
                wait_until(Instant::now() + START_WITHIN, transmitting);
                can.abort(handed).expect("abort");
            }
            _ => {}
        }
        let deadline = Instant::now() + esp_hal::time::Duration::from_millis(u64::try_from(WAIT.as_millis()).unwrap_or(2000));
        let outcome = loop {
            assert!(Instant::now() < deadline, "round {round}: no report");
            if let Some(Event::Transmitted { id, outcome }) = can.receive_event_timeout(WAIT).expect("events")
                && id == handed
            {
                break outcome;
            }
        };
        let report = match outcome {
            Outcome::Sent(_) => 0,
            Outcome::Aborted(Abort::Confirmed) => 1,
            Outcome::Aborted(Abort::Unconfirmed) => 2,
            _ => 3,
        };
        seen[case][report] += 1;
        println!("round {round} {}: {}", ['A', 'B', 'C'][case], REPORTS[report]);
    }
    for (case, counts) in seen.iter().enumerate() {
        for (report, count) in counts.iter().enumerate() {
            if *count > 0 {
                println!("summary {}: {}: {count}", ['A', 'B', 'C'][case], REPORTS[report]);
            }
        }
    }
    println!("done: {} rounds", 3 * ROUNDS_EACH);
    loop {
        core::hint::spin_loop();
    }
}
