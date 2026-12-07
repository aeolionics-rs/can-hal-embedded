// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the ESP32-C5 CAN FD controller's error events with no bus: why a frame was given
//! up, the error warning ([`BusState::ErrorWarning`]) and bus errors
//! ([`Event::BusError`]), reported only when asked for and counted either way.
//!
//! 1. Bus errors not reported. TX on GPIO4 and RX on GPIO5, not joined,
//!    open drain with their pull-ups: the controller reads every bit it sends as recessive, so
//!    each attempt is a bit error, and it goes bus-off. The state rises on the
//!    way, through the warning level and error passive, but errors this close
//!    together can carry the counter past a step before the interrupt reads
//!    it, merging the step into the next. The frame is given up as
//!    [`Failure::BusOff`], no bus error is reported, but they are counted.
//!    After `recover`, error active.
//! 2. The same with bus errors reported: a bit error, then form errors (the
//!    core's, in its error flags), as many reported as counted.
//! 3. TX and RX on GPIO4 alone (the self-test pin), in normal mode: the controller hears its own
//!    frame, but nobody acknowledges it. Acknowledgement errors, the warning
//!    set and error passive, where a missing acknowledgement no longer raises
//!    the counter, so it stays there; then the frame is aborted.
//!
//! Each check is logged as it passes or fails, then a summary.

#![no_std]
#![no_main]

use can_hal::{BusErrorKind, BusState, CanFrame, CanId, ConfirmedTransmit, Event, Failure, Frame, Outcome, ReceiveEvents, Recover, Statistics, TransmitId};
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

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_can() {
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
    fn note(&mut self, event: &Event<Frame, esp_hal::time::Instant>, id: TransmitId, kind: BusErrorKind) {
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

/// A channel on the controller, normal mode at 250 kbit/s with no
/// transceiver, TX on `tx` and RX on `rx` (two pins not joined), or both on
/// `tx` when `rx` is `None`.
fn channel(tx: u8, rx: Option<u8>, bus_errors: bool) -> Channel {
    let config = Config::default().with_mode(Mode::Normal).with_nominal_timing(NOMINAL_250K).with_no_transceiver(true);
    // SAFETY: the previous channel, and its pins, were released; nothing
    // else uses them, and a pin taken whole has two halves, one user each.
    let can = unsafe {
        let can = CanFd::new(TWAI0::steal(), config).expect("the configuration fits");
        if let Some(rx) = rx {
            can.with_rx(AnyPin::steal(rx)).with_tx(AnyPin::steal(tx))
        } else {
            let (rx, tx) = AnyPin::steal(tx).split();
            can.with_rx(rx).with_tx(tx)
        }
    };
    Can::new(can, &STATE, on_can, Options::default().with_bus_errors(bus_errors)).expect("the channel starts")
}

/// Phases 1 and 2: bit errors to bus-off, then recovery.
fn to_bus_off(passed: &mut u32, total: &mut u32, phase: u8, bus_errors: bool) {
    let mut can = channel(TX, Some(RX), bus_errors);
    let frame = Frame::Can(CanFrame::new(CanId::new_standard(0x7E2).expect("a standard id"), &[0xA5; 4]).expect("4 bytes"));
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
        // The core takes the errors after the first as form errors (seen on
        // the bench): most likely those in its own error flags, which it reads
        // back recessive.
        let bit_or_form = seen.kinds[0] + seen.kinds[4];
        check(
            passed,
            total,
            "   bit errors, then form errors, reported, as many as counted",
            seen.of_kind > 0 && u64::from(bit_or_form) == seen.bus_errors && seen.bus_errors == counted,
        );
    } else {
        // The 32 bit errors bus-off takes, if the interrupt sees each.
        check(passed, total, "   no bus error reported, but counted", seen.bus_errors == 0 && counted > 0);
    }
    let _ = can.release();
}

/// Phase 3: one pin, nobody acknowledging.
fn unacknowledged(passed: &mut u32, total: &mut u32) {
    let mut can = channel(TX, None, true);
    let frame = Frame::Can(CanFrame::new(CanId::new_standard(0x7E3).expect("a standard id"), &[0x5A; 4]).expect("4 bytes"));
    let id = can.try_transmit(&frame).expect("room for a frame");
    let mut seen = Seen::default();
    seen.take(&mut can, id, BusErrorKind::Acknowledgement, Duration::from_millis(200), |_| false);
    ConfirmedTransmit::<Frame>::abort(&mut can, id).expect("abort");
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
    println!("can-hal-esp-hal events, ESP32-C5 CAN FD: 250 kbit/s, no bus");
    let (mut passed, mut total) = (0, 0);
    to_bus_off(&mut passed, &mut total, 1, false);
    to_bus_off(&mut passed, &mut total, 2, true);
    unacknowledged(&mut passed, &mut total);
    println!("{} done: {passed} of {total} passed", if passed == total { "ok:" } else { "FAILED:" });
    loop {
        core::hint::spin_loop();
    }
}
