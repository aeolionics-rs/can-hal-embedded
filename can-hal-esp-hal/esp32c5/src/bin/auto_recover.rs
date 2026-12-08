// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks recovery from bus-off on the ESP32-C5's CAN FD controller with no
//! bus: TX on GPIO4 and RX on GPIO5, not joined, RX pulled up. The controller reads
//! every bit it sends as recessive, so each frame drives it bus-off with bit
//! errors, and RX's steady recessive is what recovery waits for.
//!
//! 1. Without [`Options::auto_recover`], the controller stays bus-off: no
//!    change of state for 200 ms after going bus-off, until `recover`.
//! 2. With it, [`CYCLES`] frames in turn: each given up as bus-off, and the
//!    controller back to error active by itself, `recover` never called.
//! 3. `recover` on a controller error active changes nothing.
//!
//! Each check is logged as it passes or fails, then a summary.

#![no_std]
#![no_main]

use can_hal::{BusState, CanFrame, CanId, ConfirmedTransmit, Event, Failure, Frame, Outcome, ReceiveEvents, TransmitId};
use can_hal_esp_hal::canfd::{Can, Options, State};
use can_hal_esp_hal_c5::{EspClock, NOMINAL_250K};
use esp_backtrace as _;
use esp_hal::canfd::{CanFd, Config, Mode};
use esp_hal::gpio::AnyPin;
use esp_hal::peripherals::TWAI0;
use esp_hal::time::{Duration, Instant};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

const TX: u8 = 4;
const RX: u8 = 5;
/// How many times phase 2 goes bus-off.
const CYCLES: u32 = 20;

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_can() {
    STATE.on_interrupt();
}

type Channel = Can<EspClock, 32>;

/// What was seen of one frame's bus-off.
#[derive(Default, Debug)]
struct Seen {
    /// Changes of bus state reported.
    changes: u32,
    /// Bus-off reported, and error active after it.
    off: bool,
    back: bool,
    outcome: Option<Outcome<Instant>>,
}

impl Seen {
    /// Takes in the events for `wait`, or until `done` says so.
    fn take(&mut self, can: &mut Channel, id: TransmitId, wait: Duration, done: impl Fn(&Self) -> bool) {
        let start = Instant::now();
        while start.elapsed() < wait && !done(self) {
            while let Some(event) = can.try_receive_event().expect("events") {
                match event {
                    Event::BusStateChanged(state) => {
                        self.changes += 1;
                        if state == BusState::BusOff {
                            self.off = true;
                        } else if state == BusState::ErrorActive && self.off {
                            self.back = true;
                        }
                    }
                    Event::Transmitted { id: done, outcome } if done == id => self.outcome = Some(outcome),
                    _ => {}
                }
            }
        }
    }

    fn given_up_as_bus_off(&self) -> bool {
        self.outcome == Some(Outcome::Failed(Failure::BusOff))
    }
}

fn check(passed: &mut u32, total: &mut u32, what: &str, good: bool) {
    *total += 1;
    if good {
        *passed += 1;
        println!("ok: {what}");
    } else {
        println!("FAILED: {what}");
    }
}

/// A channel, normal mode at 250 kbit/s, TX and RX on two pins not joined.
fn channel(auto_recover: bool) -> Channel {
    let config = Config::default().with_mode(Mode::Normal).with_nominal_timing(NOMINAL_250K).with_no_transceiver(true);
    // SAFETY: the previous channel, and its pins, were released; nothing
    // else uses them.
    let can = unsafe { CanFd::new(TWAI0::steal(), config).expect("the configuration fits").with_rx(AnyPin::steal(RX)).with_tx(AnyPin::steal(TX)) };
    Can::new(can, &STATE, on_can, Options::default().with_auto_recover(auto_recover)).expect("the channel starts")
}

/// Hands over a frame, which drives the controller bus-off.
fn send(can: &mut Channel) -> TransmitId {
    let frame = Frame::Can(CanFrame::new(CanId::new_standard(0x7E4).expect("a standard id"), &[0xC3; 4]).expect("4 bytes"));
    can.try_transmit(&frame).expect("room for a frame")
}

/// Phase 1: no recovery until asked for.
fn stays_bus_off(passed: &mut u32, total: &mut u32) {
    let mut can = channel(false);
    let id = send(&mut can);
    let mut seen = Seen::default();
    seen.take(&mut can, id, Duration::from_secs(1), |seen| seen.off && seen.outcome.is_some());
    seen.take(&mut can, id, Duration::from_millis(200), |seen| seen.back);
    let stayed = seen.off && !seen.back;
    can.recover();
    seen.take(&mut can, id, Duration::from_secs(1), |seen| seen.back);
    println!("1. {seen:?}");
    check(passed, total, "   bus-off, the frame given up as bus-off", seen.off && seen.given_up_as_bus_off());
    check(passed, total, "   still bus-off 200 ms later", stayed);
    check(passed, total, "   error active after recover", seen.back);
    let _ = can.release();
}

/// Phases 2 and 3: recovery by itself, and `recover` doing nothing.
fn recovers_by_itself(passed: &mut u32, total: &mut u32) {
    let mut can = channel(true);
    let mut recovered = 0;
    let mut given_up = 0;
    let started = Instant::now();
    for cycle in 0..CYCLES {
        let id = send(&mut can);
        let mut seen = Seen::default();
        seen.take(&mut can, id, Duration::from_secs(1), |seen| seen.back && seen.outcome.is_some());
        if seen.back {
            recovered += 1;
        }
        if seen.given_up_as_bus_off() {
            given_up += 1;
        }
        if !seen.back || !seen.given_up_as_bus_off() {
            println!("   cycle {cycle}: {seen:?}");
        }
    }
    println!("2. {recovered} of {CYCLES} recovered, {given_up} given up as bus-off, in {} ms", started.elapsed().as_millis());
    check(passed, total, "   each frame given up as bus-off", given_up == CYCLES);
    check(passed, total, "   error active again by itself each time", recovered == CYCLES);

    can.recover();
    let mut seen = Seen::default();
    seen.take(&mut can, TransmitId(u32::MAX), Duration::from_millis(100), |_| false);
    println!("3. {seen:?}");
    check(passed, total, "   recover while error active: no change of state", seen.changes == 0);
    let _ = can.release();
}

#[esp_hal::main]
fn main() -> ! {
    let _peripherals = esp_hal::init(esp_hal::Config::default());
    println!("can-hal-esp-hal auto_recover, ESP32-C5 CAN FD: 250 kbit/s, no bus");
    let (mut passed, mut total) = (0, 0);
    stays_bus_off(&mut passed, &mut total);
    recovers_by_itself(&mut passed, &mut total);
    println!("{} done: {passed} of {total} passed", if passed == total { "ok:" } else { "FAILED:" });
    loop {
        core::hint::spin_loop();
    }
}
