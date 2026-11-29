// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Sends confirmed frames on a classic CAN bus at 250 kbit/s through a
//! transceiver (TX GPIO25, RX GPIO26), in normal mode: it acknowledges other
//! nodes' frames, and needs one to acknowledge its own.
//!
//! Only standard (11-bit) identifiers, from 0x7A0, so as to stay clear of
//! protocols that use extended identifiers only. Every two seconds a round:
//!
//! 1. Six frames handed over back to back, more than the controller's
//!    transmit buffers hold: the last are refused `Full`.
//! 2. The last frame taken aborted at once, while it waits behind the others:
//!    reported `Aborted` in its place in the order, and never on the bus.
//! 3. The events printed: a report per frame taken, in the order handed over.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{BusStatus, CanFrame, CanId, ConfirmedTransmit, Event, Frame, ReceiveEvents, Statistics, TransmitId, TryTransmitError};
use can_hal_esp_hal::canfd::{Can, Error, Options, State};
use can_hal_esp_hal_c5::{EspClock, NOMINAL_250K};
use esp_backtrace as _;
use esp_hal::canfd::{CanFd, Config, Mode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

/// The first identifier of a round's burst.
const BASE_ID: u16 = 0x7A0;

/// Frames a round hands over.
const BURST: usize = 6;

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_can() {
    STATE.on_interrupt();
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let config = Config::default().with_mode(Mode::Normal).with_nominal_timing(NOMINAL_250K);
    let can = CanFd::new(peripherals.TWAI0, config).expect("the configuration fits").with_rx(peripherals.GPIO26).with_tx(peripherals.GPIO25);
    let mut can = Can::new(can, &STATE, on_can, Options::default()).expect("the channel starts");
    let capacity = ConfirmedTransmit::<Frame>::capacity(&can);
    println!("can-hal-esp-hal send, ESP32-C5: normal mode, 250 kbit/s, standard ids from {BASE_ID:03X}, capacity {capacity}");

    let mut round: u8 = 0;
    loop {
        // Back to back, nothing printed between, so the buffers fill.
        let mut results: [Option<Result<TransmitId, TryTransmitError<Error>>>; BURST] = [None; BURST];
        for (index, result) in results.iter_mut().enumerate() {
            let offset = u16::try_from(index).unwrap_or(0);
            let frame = CanFrame::new(CanId::Standard(BASE_ID + offset), &[round, u8::try_from(index).unwrap_or(0)]).expect("a classic frame");
            *result = Some(can.try_transmit(&frame));
        }
        let last = results.iter().rev().find_map(|result| result.and_then(Result::ok));
        let aborted = last.map(|id| (id, ConfirmedTransmit::<CanFrame>::abort(&mut can, id)));

        println!("round {round}:");
        for (index, result) in results.iter().enumerate() {
            match result {
                Some(Ok(id)) => println!("  {:03X} handed over {id:?}", BASE_ID + u16::try_from(index).unwrap_or(0)),
                Some(Err(error)) => println!("  {:03X} not handed over: {error:?}", BASE_ID + u16::try_from(index).unwrap_or(0)),
                None => {}
            }
        }
        if let Some((id, result)) = aborted {
            println!("  abort {id:?}: {result:?}");
        }
        while let Some(event) = can.receive_event_timeout(Duration::from_millis(500)).expect("events") {
            match event {
                Event::Transmitted { id, outcome } => println!("  report {id:?}: {outcome:?}"),
                Event::Received(received) => println!("  received {:?}", received.frame()),
                Event::BusStateChanged(state) => println!("  bus state: {state:?}"),
                other => println!("  {other:?}"),
            }
        }
        println!("  {:?}, {:?}; {:?}", can.bus_state().expect("bus state"), can.error_counters().expect("counters"), can.statistics().expect("statistics"));
        round = round.wrapping_add(1);
        let pause = esp_hal::time::Instant::now();
        while pause.elapsed() < esp_hal::time::Duration::from_millis(1500) {
            core::hint::spin_loop();
        }
    }
}
