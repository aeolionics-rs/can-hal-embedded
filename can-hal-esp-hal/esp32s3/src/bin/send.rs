// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Sends confirmed frames on a classic CAN bus at 250 kbit/s through a
//! transceiver (TX GPIO5, RX GPIO6, the CAN base of an Atom-sized S3 board),
//! in normal mode: it acknowledges other nodes' frames, and needs one to
//! acknowledge its own.
//!
//! Only standard (11-bit) identifiers, from 0x7B0, so as to stay clear of
//! protocols that use extended identifiers only. Every two seconds a round:
//!
//! 1. Three frames handed over back to back. The TWAI has one transmit
//!    buffer, so the second and third are refused `Full`.
//! 2. The frame taken aborted at once: on an idle bus its transmission has
//!    started by then, so it goes, but is reported `Aborted(Unconfirmed)`,
//!    as the controller can't say so; if it had to wait, `Aborted(Confirmed)`.
//! 3. Then frames handed over one at a time as each report frees the buffer,
//!    five in all, to show the reports in order.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{BusStatus, CanFrame, CanId, ConfirmedTransmit, Event, ReceiveEvents, Statistics, TransmitId, TryTransmitError};
use can_hal_esp_hal::twai::{Can, Controller, Error, Options, State};
use can_hal_esp_hal_s3::{BAUD_250K, EspClock};
use esp_backtrace as _;
use esp_hal::twai::{TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

/// The first identifier of a round's burst.
const BASE_ID: u16 = 0x7B0;

/// Frames handed over back to back.
const BURST: usize = 3;

/// Frames handed over one at a time after the burst.
const PACED: u8 = 5;

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

fn frame(id: u16, round: u8, index: u8) -> CanFrame {
    CanFrame::new(CanId::Standard(id), &[round, index]).expect("a classic frame")
}

fn print_event(event: &Event<CanFrame, esp_hal::time::Instant>) {
    match event {
        Event::Transmitted { id, outcome } => println!("  report {id:?}: {outcome:?}"),
        Event::Received(received) => println!("  received {:?}", received.frame()),
        Event::BusStateChanged(state) => println!("  bus state: {state:?}"),
        other => println!("  {other:?}"),
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let config = TwaiConfiguration::new(peripherals.TWAI0, peripherals.GPIO6, peripherals.GPIO5, BAUD_250K, TwaiMode::Normal);
    let mut can = Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default()).expect("the channel starts");
    println!("can-hal-esp-hal send, ESP32-S3 TWAI: normal mode, 250 kbit/s, standard ids from {BASE_ID:03X}, capacity {}", can.capacity());

    let mut round: u8 = 0;
    loop {
        let mut results: [Option<Result<TransmitId, TryTransmitError<Error>>>; BURST] = [None; BURST];
        for (index, result) in results.iter_mut().enumerate() {
            let index = u8::try_from(index).unwrap_or(0);
            *result = Some(can.try_transmit(&frame(BASE_ID + u16::from(index), round, index)));
        }
        let taken = results.iter().find_map(|result| result.and_then(Result::ok));
        let aborted = taken.map(|id| (id, can.abort(id)));

        println!("round {round}:");
        for (index, result) in results.iter().enumerate() {
            let id = BASE_ID + u16::try_from(index).unwrap_or(0);
            match result {
                Some(Ok(transmit)) => println!("  {id:03X} handed over {transmit:?}"),
                Some(Err(error)) => println!("  {id:03X} not handed over: {error:?}"),
                None => {}
            }
        }
        if let Some((id, result)) = aborted {
            println!("  abort {id:?}: {result:?}");
        }
        // One at a time, each as soon as the last report frees the buffer.
        let paced_id = BASE_ID + 8;
        let mut sent = 0;
        while sent < PACED {
            match can.try_transmit(&frame(paced_id, round, sent)) {
                Ok(id) => {
                    println!("  {paced_id:03X} #{sent} handed over {id:?}");
                    sent += 1;
                }
                Err(TryTransmitError::Full) => {}
                Err(error) => {
                    println!("  {paced_id:03X} #{sent} not handed over: {error:?}");
                    break;
                }
            }
            while let Some(event) = can.try_receive_event().expect("events") {
                print_event(&event);
            }
        }
        while let Some(event) = can.receive_event_timeout(Duration::from_millis(500)).expect("events") {
            print_event(&event);
        }
        println!("  {:?}, {:?}; {:?}", can.bus_state().expect("bus state"), can.error_counters().expect("counters"), can.statistics().expect("statistics"));
        round = round.wrapping_add(1);
        let pause = esp_hal::time::Instant::now();
        while pause.elapsed() < esp_hal::time::Duration::from_millis(1500) {
            core::hint::spin_loop();
        }
    }
}
