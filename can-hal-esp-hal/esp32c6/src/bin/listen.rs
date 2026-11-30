// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Listens to a classic CAN bus at 250 kbit/s through a transceiver, never
//! driving it: the TWAI in listen-only mode sends no frames, no
//! acknowledgements and no error frames. TX and RX are the `NanoC6`'s Grove
//! port's ([`BUS_TX`], [`BUS_RX`]), its controller [`ON_BUS`].
//!
//! It prints the first frames it hears, then every five seconds what it has
//! heard: frames per second, the identifiers seen and how often, the bus
//! state, the error counters and the channel's statistics. In listen-only
//! mode esp-hal holds the receive error counter at 128 (an errata
//! workaround), so the bus state reads error passive.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{BusStatus, CanFrame, CanId, Event, ReceiveEvents, Statistics};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_c6::{BAUD_250K, BUS_RX, BUS_TX, EspClock, ON_BUS, bus_pins};
use esp_backtrace as _;
use esp_hal::time::Instant;
use esp_hal::twai::{TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

/// Frames printed whole before the summaries take over.
const PRINT_FIRST: u32 = 20;

/// Identifiers counted; more are counted together as others.
const IDS: usize = 64;

/// How often a summary is printed.
const SUMMARY: Duration = Duration::from_secs(5);

static STATE: State<EspClock, 64> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

/// The identifiers heard and how often, the rest counted together.
struct Seen {
    ids: [(u32, u32); IDS],
    len: usize,
    others: u32,
}

impl Seen {
    const fn new() -> Self {
        Self { ids: [(0, 0); IDS], len: 0, others: 0 }
    }

    fn count(&mut self, id: u32) {
        if let Some(entry) = self.ids[..self.len].iter_mut().find(|(seen, _)| *seen == id) {
            entry.1 += 1;
        } else if self.len < IDS {
            self.ids[self.len] = (id, 1);
            self.len += 1;
        } else {
            self.others += 1;
        }
    }
}

/// An identifier, with its top bit set for an extended one.
fn raw(id: CanId) -> u32 {
    match id {
        CanId::Standard(id) => u32::from(id),
        CanId::Extended(id) => id | 0x8000_0000,
    }
}

fn print_frame(frame: &CanFrame) {
    let id = raw(frame.id());
    let x = if id & 0x8000_0000 != 0 { "x" } else { "" };
    if frame.is_remote_frame() {
        println!("  {:08X}{x} remote dlc {}", id & 0x1FFF_FFFF, frame.dlc());
    } else {
        println!("  {:08X}{x} [{}] {:02X?}", id & 0x1FFF_FFFF, frame.dlc(), frame.data());
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // SAFETY: nothing else uses the transceiver's pins.
    let (rx, tx) = unsafe { bus_pins() };
    let config = match ON_BUS {
        Controller::Twai1 => TwaiConfiguration::new(peripherals.TWAI1, rx, tx, BAUD_250K, TwaiMode::ListenOnly),
        _ => TwaiConfiguration::new(peripherals.TWAI0, rx, tx, BAUD_250K, TwaiMode::ListenOnly),
    };
    let mut can = Can::new(config, ON_BUS, &STATE, on_twai, Options::default()).expect("the channel starts");
    println!("can-hal-esp-hal listen-only, ESP32-C6 {ON_BUS:?}: 250 kbit/s, sample point 87.5%, TX GPIO{BUS_TX}, RX GPIO{BUS_RX}");

    let mut seen = Seen::new();
    let mut frames: u32 = 0;
    let mut since: u32 = 0;
    let mut last = Instant::now();
    loop {
        match can.receive_event_timeout(Duration::from_millis(100)).expect("events") {
            Some(Event::Received(received)) => {
                let frame = received.frame();
                frames = frames.wrapping_add(1);
                since = since.wrapping_add(1);
                seen.count(raw(frame.id()));
                if frames <= PRINT_FIRST {
                    print_frame(frame);
                }
            }
            Some(Event::BusStateChanged(state)) => println!("bus state: {state:?}"),
            Some(Event::Transmitted { id, outcome }) => println!("transmitted {id:?}: {outcome:?} (in listen-only?)"),
            Some(other) => println!("{other:?}"),
            None => {}
        }
        let elapsed = last.elapsed();
        if elapsed.as_micros() >= u64::try_from(SUMMARY.as_micros()).unwrap_or(u64::MAX) {
            let per_second = u64::from(since) * 1_000_000 / elapsed.as_micros().max(1);
            println!(
                "{frames} frames, {per_second}/s; {:?}, {:?}; {:?}",
                can.bus_state().expect("bus state"),
                can.error_counters().expect("counters"),
                can.statistics().expect("statistics")
            );
            for (id, count) in &seen.ids[..seen.len] {
                println!("  {:08X}{} x{count}", id & 0x1FFF_FFFF, if id & 0x8000_0000 != 0 { "x" } else { "" });
            }
            if seen.others > 0 {
                println!("  others x{}", seen.others);
            }
            seen = Seen::new();
            since = 0;
            last = Instant::now();
        }
    }
}
