// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the confirmed channel's error events with no bus: why a frame was given up, the error
//! warning ([`BusState::ErrorWarning`]) and bus errors ([`Event::BusError`]), reported only when asked
//! for and counted either way.
//!
//! 1. Bus errors not reported. TX on GPIO 7 and RX on GPIO 8, not joined, RX pulled up: the
//!    controller reads every bit it sends as recessive, so each attempt is a bit error, and it goes
//!    bus-off. The state rises on the way, through the warning level and error passive, but the
//!    channel reads the driver's latest state when it looks, so a climb this fast may merge a step
//!    into the next. The frame is given up as [`Failure::BusOff`], no bus error is reported, but
//!    they are counted. After `recover`, error active.
//! 2. The same with bus errors reported: bit errors among them, as many reported as counted. The
//!    ESP32-S3 reports only bit errors; the FD controller (on an ESP32-C5) reported as many form
//!    errors as bit errors, two to each attempt, so it went bus-off in half the attempts.
//! 3. TX and RX on GPIO 7 alone, in normal mode: the controller hears its own frame, but nobody
//!    acknowledges it. Acknowledgement errors, the warning set and error passive, where a missing
//!    acknowledgement no longer raises the counter, so it stays there; then the frame is aborted.
//!
//! The pins are free on an M5Stack `AtomS3` Lite, beside the Atomic CAN Base's 5 and 6. Set others
//! with `ESP_TWAI_EVENTS_TX` and `ESP_TWAI_EVENTS_RX` at build time: names of their own, as a
//! board's `ESP_TWAI_TX` and `ESP_TWAI_RX` are on a bus, which this mustn't be. Each check is
//! logged as it passes or fails, then a summary.

use std::sync::Arc;
use std::time::{Duration, Instant};

use can_hal::{BusErrorKind, BusState, CanFrame, CanId, ConfirmedTransmit, Event, Failure, Outcome, ReceiveEvents, Recover, Statistics, TransmitId};
use can_hal_esp_idf::{Config, ConfirmedChannel, Twai};
use esp_idf_svc::hal::gpio::{AnyInputPin, AnyOutputPin};

const TX: u8 = pin(option_env!("ESP_TWAI_EVENTS_TX"), 7);
const RX: u8 = pin(option_env!("ESP_TWAI_EVENTS_RX"), 8);

/// A pin number set at build time, or `default`.
const fn pin(set: Option<&str>, default: u8) -> u8 {
    match set {
        Some(set) => match u8::from_str_radix(set, 10) {
            Ok(pin) => pin,
            Err(_) => panic!("a pin is a number"),
        },
        None => default,
    }
}

const BITRATE: u32 = 125_000;

/// What a phase saw.
#[derive(Default, Debug)]
struct Seen {
    /// Bus errors reported, how many of them were of the kind looked for, and all of them by kind:
    /// bit, bit recessive, bit dominant, stuff, form, acknowledgement, CRC, other.
    bus_errors: u64,
    of_kind: u64,
    kinds: [u32; 8],
    /// The changes of bus state reported: how many, and the first few, in
    /// order.
    changes: usize,
    states: [Option<BusState>; 4],
    outcome: Option<Outcome<Duration>>,
}

impl Seen {
    fn note(&mut self, event: &Event<CanFrame, Duration>, id: TransmitId, kind: BusErrorKind) {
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

    /// Whether the changes reported rose to bus-off, each more severe than the one before (a
    /// step may be merged into the next), and then, the last, to error active.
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
    fn take(&mut self, channel: &mut ConfirmedChannel, id: TransmitId, kind: BusErrorKind, wait: Duration, done: impl Fn(&Self) -> bool) -> anyhow::Result<()> {
        let until = Instant::now() + wait;
        while !done(self) {
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() {
                break;
            }
            if let Some(event) = channel.receive_event_timeout(left.min(Duration::from_millis(10)))? {
                self.note(&event, id, kind);
            }
        }
        Ok(())
    }
}

fn check(passed: &mut u32, total: &mut u32, what: &str, good: bool) {
    *total += 1;
    if good {
        *passed += 1;
        log::info!("ok: {what}");
    } else {
        log::error!("FAILED: {what}");
    }
}

/// The controller, started in normal mode, TX on `tx` and RX on `rx`, reporting bus errors or not.
fn channel(tx: u8, rx: u8, bus_errors: bool) -> anyhow::Result<ConfirmedChannel> {
    // SAFETY: this example uses the pins for nothing else, one at a time.
    let (tx_pin, rx_pin) = unsafe { (AnyOutputPin::steal(tx), AnyInputPin::steal(rx)) };
    let twai = Arc::new(Twai::new(tx_pin, rx_pin, Config::new(BITRATE).with_bus_errors(bus_errors)));
    twai.start()?;
    if rx != tx {
        // RX recessive with nothing driving it.
        // SAFETY: a pull-up on a pin this example holds.
        esp_idf_svc::sys::esp!(unsafe { esp_idf_svc::sys::gpio_pullup_en(i32::from(rx)) })?;
    }
    Ok(ConfirmedChannel::new(twai, 1))
}

fn frame(id: u16) -> CanFrame {
    CanFrame::new(CanId::new_standard(id).expect("a standard id"), &[0xA5; 4]).expect("4 bytes")
}

/// Phases 1 and 2: bit errors to bus-off, then recovery.
fn to_bus_off(passed: &mut u32, total: &mut u32, phase: u8, bus_errors: bool) -> anyhow::Result<()> {
    let mut channel = channel(TX, RX, bus_errors)?;
    let id = channel.try_transmit(&frame(0x7E2)).map_err(|e| anyhow::anyhow!("{e:?}"))?;
    let mut seen = Seen::default();
    seen.take(&mut channel, id, BusErrorKind::Bit, Duration::from_secs(1), |seen| seen.reached(BusState::BusOff) && seen.outcome.is_some())?;
    let counted = channel.statistics()?.bus_errors.unwrap_or(0);
    channel.recover()?;
    seen.take(&mut channel, id, BusErrorKind::Bit, Duration::from_secs(1), |seen| seen.reached(BusState::ErrorActive))?;
    log::info!("{phase}. {seen:?}; {counted} bus errors counted");
    check(passed, total, "   up to bus-off, more severe each change, then error active, the last", seen.up_and_back());
    check(passed, total, "   the frame given up as bus-off", seen.outcome == Some(Outcome::Failed(Failure::BusOff)));
    let after = channel.try_transmit(&frame(0x7E4));
    log::info!("   a frame handed over after recovery: {after:?}");
    check(passed, total, "   a frame can be handed over after recovery", after.is_ok());
    if bus_errors {
        check(passed, total, "   bit errors among those reported, as many as counted", seen.of_kind > 0 && seen.bus_errors == counted);
    } else {
        check(passed, total, "   no bus error reported, but counted", seen.bus_errors == 0 && counted > 0);
    }
    channel.twai().stop()?;
    Ok(())
}

/// Phase 3: one pin, nobody acknowledging.
fn unacknowledged(passed: &mut u32, total: &mut u32) -> anyhow::Result<()> {
    let mut channel = channel(TX, TX, true)?;
    let id = channel.try_transmit(&frame(0x7E3)).map_err(|e| anyhow::anyhow!("{e:?}"))?;
    let mut seen = Seen::default();
    seen.take(&mut channel, id, BusErrorKind::Acknowledgement, Duration::from_millis(200), |_| false)?;
    channel.abort(id).map_err(|e| anyhow::anyhow!("{e:?}"))?;
    seen.take(&mut channel, id, BusErrorKind::Acknowledgement, Duration::from_millis(200), |seen| seen.outcome.is_some())?;
    let counted = channel.statistics()?.bus_errors.unwrap_or(0);
    log::info!("3. {seen:?}; {counted} bus errors counted");
    // Some are left out once the queue is near full: as many reported as counted, at most.
    check(passed, total, "   acknowledgement errors, all of them", seen.bus_errors > 0 && seen.of_kind == seen.bus_errors && seen.bus_errors <= counted);
    check(
        passed,
        total,
        "   the warning level then error passive, not bus-off",
        seen.states[..2] == [Some(BusState::ErrorWarning), Some(BusState::ErrorPassive)] && !seen.reached(BusState::BusOff),
    );
    check(passed, total, "   the frame aborted", matches!(seen.outcome, Some(Outcome::Aborted(_))));
    channel.twai().stop()?;
    Ok(())
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    log::info!("can-hal-esp-idf events: {BITRATE} bit/s, no bus");
    let (mut passed, mut total) = (0, 0);
    to_bus_off(&mut passed, &mut total, 1, false)?;
    to_bus_off(&mut passed, &mut total, 2, true)?;
    unacknowledged(&mut passed, &mut total)?;
    if passed == total {
        log::info!("ok: done: {passed} of {total} passed");
    } else {
        log::error!("FAILED: done: {passed} of {total} passed");
    }
    Ok(())
}
