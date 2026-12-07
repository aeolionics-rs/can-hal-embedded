// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the ESP32-S3 TWAI's error events with no bus: why a frame was given
//! up, the error warning ([`BusState::ErrorWarning`]) and bus errors
//! ([`Event::BusError`]), reported only when asked for and counted either way.
//!
//! 1. Bus errors not reported. TX on GPIO7 and RX on GPIO8, not joined, RX
//!    pulled up: the controller reads every bit it sends as recessive, so
//!    each attempt is a bit error, and it goes bus-off. The state rises on the
//!    way, through the warning level and error passive, but errors this close
//!    together can carry the counter past a step before the interrupt reads
//!    it, merging the step into the next. The frame is given up as
//!    [`Failure::BusOff`], no bus error is reported, but they are counted.
//!    After `recover`, error active.
//! 2. The same with bus errors reported: each a bit error, as many reported as
//!    counted.
//! 3. TX and RX on GPIO7 alone, in normal mode: the controller hears its own
//!    frame, but nobody acknowledges it. Acknowledgement errors, the warning
//!    set and error passive, where a missing acknowledgement no longer raises
//!    the counter, so it stays there; then the frame is aborted.
//!
//! Each check is logged as it passes or fails, then a summary.

#![no_std]
#![no_main]

use can_hal::{BusErrorKind, BusState, CanFrame, CanId, ConfirmedTransmit, Event, Failure, Outcome, ReceiveEvents, Recover, Statistics, TransmitId};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_s3::EspClock;
use esp_backtrace as _;
use esp_hal::gpio::AnyPin;
use esp_hal::peripherals::TWAI0;
use esp_hal::time::{Duration, Instant};
use esp_hal::twai::{BaudRate, TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

const TX: u8 = 7;
const RX: u8 = 8;
/// The one pin for phase 3: not the self-test pin, GPIO4, where on an
/// `AtomS3` Lite the controller never started a frame (seen on the bench),
/// most likely as the board's IR LED driver on that pin holds the line low.
const ONE: u8 = 7;

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

type Channel = Can<EspClock, 32>;

/// What a phase saw.
#[derive(Default, Debug)]
struct Seen {
    /// Bus errors reported, and how many of them were of the kind looked for.
    bus_errors: u64,
    of_kind: u64,
    /// Bus errors by kind: bit, bit recessive, bit dominant, stuff, form,
    /// acknowledgement, CRC, other.
    kinds: [u32; 8],
    /// The changes of bus state reported: how many, and the first few, in
    /// order.
    changes: usize,
    states: [Option<BusState>; 4],
    outcome: Option<Outcome<esp_hal::time::Instant>>,
}

impl Seen {
    fn note(&mut self, event: &Event<CanFrame, esp_hal::time::Instant>, id: TransmitId, kind: BusErrorKind) {
        match *event {
            Event::BusError(found) => {
                self.bus_errors += 1;
                let index = match found {
                    BusErrorKind::Bit => 0,
                    BusErrorKind::BitRecessive => 1,
                    BusErrorKind::BitDominant => 2,
                    BusErrorKind::Stuff => 3,
                    BusErrorKind::Form => 4,
                    BusErrorKind::Acknowledgement => 5,
                    BusErrorKind::Crc => 6,
                    _ => 7,
                };
                self.kinds[index] += 1;
                if found == kind {
                    self.of_kind += 1;
                }
            }
            Event::BusStateChanged(state) => {
                if let Some(slot) = self.states.get_mut(self.changes) {
                    *slot = Some(state);
                }
                self.changes += 1;
            }
            Event::Transmitted { id: done, outcome } if done == id => self.outcome = Some(outcome),
            _ => {}
        }
    }

    /// Whether the changes reported rose to bus-off, each more severe than the
    /// one before (a step may be merged into the next), and then, the last, to
    /// error active.
    fn up_and_back(&self) -> bool {
        let rank = |state: &Option<BusState>| match state {
            Some(BusState::ErrorActive) => 0,
            Some(BusState::ErrorWarning) => 1,
            Some(BusState::ErrorPassive) => 2,
            Some(BusState::BusOff) => 3,
            _ => 4,
        };
        let Some(off) = self.states.iter().position(|state| *state == Some(BusState::BusOff)) else { return false };
        let up = &self.states[..=off];
        up.windows(2).all(|pair| rank(&pair[0]) < rank(&pair[1])) && rank(&up[0]) >= 1 && self.changes == off + 2 && self.states.get(off + 1) == Some(&Some(BusState::ErrorActive))
    }

    /// Whether a change of bus state to `state` was reported.
    fn reached(&self, state: BusState) -> bool {
        self.states.contains(&Some(state))
    }

    /// Takes in the events for `wait`, or until `done` says so.
    fn take(&mut self, can: &mut Channel, id: TransmitId, kind: BusErrorKind, wait: Duration, done: impl Fn(&Self) -> bool) {
        let start = Instant::now();
        while start.elapsed() < wait && !done(self) {
            while let Some(event) = can.try_receive_event().expect("events") {
                self.note(&event, id, kind);
            }
        }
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

/// A channel on TWAI0, normal mode at 125 kbit/s, TX on `tx` and RX on `rx`
/// (two pins not joined), or both on `tx` when `rx` is `None`.
fn channel(tx: u8, rx: Option<u8>, bus_errors: bool) -> Channel {
    // SAFETY: the previous channel on TWAI0, and its pins, were released;
    // nothing else uses them, and a pin taken whole has two halves, one user
    // each.
    let config = unsafe {
        let twai = TWAI0::steal();
        if let Some(rx) = rx {
            TwaiConfiguration::new_no_transceiver(twai, AnyPin::steal(rx), AnyPin::steal(tx), BaudRate::B125K, TwaiMode::Normal)
        } else {
            let (rx, tx) = AnyPin::steal(tx).split();
            TwaiConfiguration::new_no_transceiver(twai, rx, tx, BaudRate::B125K, TwaiMode::Normal)
        }
    };
    Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default().with_bus_errors(bus_errors)).expect("the channel starts")
}

/// Phases 1 and 2: bit errors to bus-off, then recovery.
fn to_bus_off(passed: &mut u32, total: &mut u32, phase: u8, bus_errors: bool) {
    let mut can = channel(TX, Some(RX), bus_errors);
    let frame = CanFrame::new(CanId::new_standard(0x7E2).expect("a standard id"), &[0xA5; 4]).expect("4 bytes");
    let id = can.try_transmit(&frame).expect("room for a frame");
    let mut seen = Seen::default();
    seen.take(&mut can, id, BusErrorKind::Bit, Duration::from_secs(1), |seen| seen.reached(BusState::BusOff) && seen.outcome.is_some());
    let counted = can.statistics().expect("statistics").bus_errors.unwrap_or(0);
    can.recover().expect("recover");
    seen.take(&mut can, id, BusErrorKind::Bit, Duration::from_secs(1), |seen| seen.reached(BusState::ErrorActive));
    println!("{phase}. {seen:?}; {counted} bus errors counted");
    check(passed, total, "   up to bus-off, more severe each change, then error active, the last", seen.up_and_back());
    check(passed, total, "   the frame given up as bus-off", seen.outcome == Some(Outcome::Failed(Failure::BusOff)));
    if bus_errors {
        check(passed, total, "   bit errors reported, as many as counted", seen.bus_errors > 0 && seen.of_kind == seen.bus_errors && seen.bus_errors == counted);
    } else {
        // Possibly fewer than the 32 bit errors bus-off takes: the ESP32's
        // bus-error interrupt misses some (seen on the bench).
        check(passed, total, "   no bus error reported, but counted", seen.bus_errors == 0 && counted > 0);
    }
    let _ = can.release();
}

/// Phase 3: one pin, nobody acknowledging.
fn unacknowledged(passed: &mut u32, total: &mut u32) {
    let mut can = channel(ONE, None, true);
    let frame = CanFrame::new(CanId::new_standard(0x7E3).expect("a standard id"), &[0x5A; 4]).expect("4 bytes");
    let id = can.try_transmit(&frame).expect("room for a frame");
    let mut seen = Seen::default();
    seen.take(&mut can, id, BusErrorKind::Acknowledgement, Duration::from_millis(200), |_| false);
    can.abort(id).expect("abort");
    seen.take(&mut can, id, BusErrorKind::Acknowledgement, Duration::from_millis(100), |seen| seen.outcome.is_some());
    let counted = can.statistics().expect("statistics").bus_errors.unwrap_or(0);
    println!("3. {seen:?}; {counted} bus errors counted");
    check(passed, total, "   acknowledgement errors, all of them", seen.bus_errors > 0 && seen.of_kind == seen.bus_errors);
    check(
        passed,
        total,
        "   the warning level then error passive, not bus-off",
        seen.states[..2] == [Some(BusState::ErrorWarning), Some(BusState::ErrorPassive)] && !seen.reached(BusState::BusOff),
    );
    check(passed, total, "   the frame aborted", matches!(seen.outcome, Some(Outcome::Aborted(_))));
    let _ = can.release();
}

#[esp_hal::main]
fn main() -> ! {
    let _peripherals = esp_hal::init(esp_hal::Config::default());
    println!("can-hal-esp-hal events, ESP32-S3 TWAI: 125 kbit/s, no bus");
    let (mut passed, mut total) = (0, 0);
    to_bus_off(&mut passed, &mut total, 1, false);
    to_bus_off(&mut passed, &mut total, 2, true);
    unacknowledged(&mut passed, &mut total);
    println!("{} done: {passed} of {total} passed", if passed == total { "ok:" } else { "FAILED:" });
    loop {
        core::hint::spin_loop();
    }
}
