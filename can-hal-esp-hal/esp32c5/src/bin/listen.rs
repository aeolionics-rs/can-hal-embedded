// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Listens to a classic CAN bus at 250 kbit/s through a transceiver, never
//! driving it: the controller in listen-only mode sends no frames, no
//! acknowledgements and no error frames, and keeps its TX pin recessive.
//! TX is GPIO25 and RX GPIO26 (a Grove CAN transceiver unit on the C5 dev
//! kit's J1 pins 12 to 15 fits them in order).
//!
//! It prints the first frames it hears, then every five seconds what it has
//! heard: frames per second, the identifiers seen and how often, the bus
//! state, the error counters and the channel's statistics.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{BusStatus, CanId, Event, Frame, ReceiveEvents, Statistics};
use can_hal_esp_hal::canfd::{Can, Options, State};
use can_hal_esp_hal_c5::{CLOCK_HZ, EspClock, NOMINAL_250K as NOMINAL};
use esp_backtrace as _;
use esp_hal::canfd::{CanFd, Config, Mode, NOMINAL_TIMING_LIMITS};
use esp_hal::time::Instant;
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
fn on_can() {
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

/// An identifier as hex, with an `x` for an extended one.
fn raw(id: CanId) -> u32 {
    match id {
        CanId::Standard(id) => u32::from(id),
        CanId::Extended(id) => id | 0x8000_0000,
    }
}

fn print_frame(frame: &Frame) {
    match frame {
        Frame::Can(can) if can.is_remote_frame() => println!("  {:08X} remote dlc {}", raw(can.id()) & 0x1FFF_FFFF, can.dlc()),
        Frame::Can(can) => println!("  {:08X}{} [{}] {:02X?}", raw(can.id()) & 0x1FFF_FFFF, if can.id().is_extended() { "x" } else { "" }, can.dlc(), can.data()),
        Frame::Fd(fd) => println!("  {:08X} FD (on a classic bus?) [{}]", raw(fd.id()) & 0x1FFF_FFFF, fd.len()),
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    assert!(NOMINAL.is_valid(&NOMINAL_TIMING_LIMITS), "the timing fits the controller");
    let config = Config::default().with_mode(Mode::ListenOnly).with_nominal_timing(NOMINAL);
    let can = CanFd::new(peripherals.TWAI0, config).expect("the configuration fits").with_rx(peripherals.GPIO26).with_tx(peripherals.GPIO25);
    let mut can = Can::new(can, &STATE, on_can, Options::default()).expect("the channel starts");
    println!(
        "can-hal-esp-hal listen-only, ESP32-C5: {} bit/s, sample point {}.{}%, TX GPIO25 (held recessive), RX GPIO26",
        NOMINAL.bit_rate(CLOCK_HZ),
        NOMINAL.sample_point_permille() / 10,
        NOMINAL.sample_point_permille() % 10
    );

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
