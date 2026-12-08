// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks recovery from bus-off with no bus: TX on GPIO 7 and RX on GPIO 8, not joined, RX pulled
//! up. The controller reads every bit it sends as recessive, so each frame drives it bus-off with
//! bit errors, and RX's steady recessive is what recovery waits for.
//!
//! 1. Without [`Config::auto_recover`], the controller stays bus-off: no change of state for
//!    200 ms after going bus-off, until `recover`.
//! 2. With it, [`CYCLES`] frames in turn: each given up as bus-off, and the controller back to
//!    error active by itself, `recover` never called. The recovery starts as the channel reads the
//!    change to bus-off.
//! 3. `recover` on a controller error active changes nothing.
//!
//! The pins are free on an M5Stack `AtomS3` Lite, beside the Atomic CAN Base's 5 and 6. Set others
//! with `ESP_TWAI_EVENTS_TX` and `ESP_TWAI_EVENTS_RX` at build time, as for the `events` example.
//! Each check is logged as it passes or fails, then a summary.

use std::sync::Arc;
use std::time::{Duration, Instant};

use can_hal::{BusState, CanFrame, CanId, ConfirmedTransmit, Event, Failure, Outcome, ReceiveEvents, TransmitId};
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
/// How many times phase 2 goes bus-off.
const CYCLES: u32 = 20;

/// What was seen of one frame's bus-off.
#[derive(Default, Debug)]
struct Seen {
    /// Changes of bus state reported.
    changes: u32,
    /// Bus-off reported, and error active after it.
    off: bool,
    back: bool,
    outcome: Option<Outcome<Duration>>,
}

impl Seen {
    /// Takes in the events for `wait`, or until `done` says so.
    fn take(&mut self, channel: &mut ConfirmedChannel, id: TransmitId, wait: Duration, done: impl Fn(&Self) -> bool) -> anyhow::Result<()> {
        let until = Instant::now() + wait;
        while !done(self) {
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() {
                break;
            }
            match channel.receive_event_timeout(left.min(Duration::from_millis(10)))? {
                Some(Event::BusStateChanged(state)) => {
                    self.changes += 1;
                    if state == BusState::BusOff {
                        self.off = true;
                    } else if state == BusState::ErrorActive && self.off {
                        self.back = true;
                    }
                }
                Some(Event::Transmitted { id: done, outcome }) if done == id => self.outcome = Some(outcome),
                _ => {}
            }
        }
        Ok(())
    }

    fn given_up_as_bus_off(&self) -> bool {
        self.outcome == Some(Outcome::Failed(Failure::BusOff))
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

/// The controller, started in normal mode, TX and RX on two pins not joined.
fn channel(auto_recover: bool) -> anyhow::Result<ConfirmedChannel> {
    // SAFETY: this example uses the pins for nothing else, one channel at a time.
    let (tx_pin, rx_pin) = unsafe { (AnyOutputPin::steal(TX), AnyInputPin::steal(RX)) };
    let twai = Arc::new(Twai::new(tx_pin, rx_pin, Config::new(BITRATE).with_auto_recover(auto_recover)));
    twai.start()?;
    // RX recessive with nothing driving it.
    // SAFETY: a pull-up on a pin this example holds.
    esp_idf_svc::sys::esp!(unsafe { esp_idf_svc::sys::gpio_pullup_en(i32::from(RX)) })?;
    Ok(ConfirmedChannel::new(twai, 1))
}

/// Hands over a frame, which drives the controller bus-off.
fn send(channel: &mut ConfirmedChannel) -> anyhow::Result<TransmitId> {
    let frame = CanFrame::new(CanId::new_standard(0x7E4).expect("a standard id"), &[0xC3; 4]).expect("4 bytes");
    channel.try_transmit(&frame).map_err(|e| anyhow::anyhow!("{e:?}"))
}

/// Phase 1: no recovery until asked for.
fn stays_bus_off(passed: &mut u32, total: &mut u32) -> anyhow::Result<()> {
    let mut channel = channel(false)?;
    let id = send(&mut channel)?;
    let mut seen = Seen::default();
    seen.take(&mut channel, id, Duration::from_secs(1), |seen| seen.off && seen.outcome.is_some())?;
    seen.take(&mut channel, id, Duration::from_millis(200), |seen| seen.back)?;
    let stayed = seen.off && !seen.back;
    channel.recover()?;
    seen.take(&mut channel, id, Duration::from_secs(1), |seen| seen.back)?;
    log::info!("1. {seen:?}");
    check(passed, total, "   bus-off, the frame given up as bus-off", seen.off && seen.given_up_as_bus_off());
    check(passed, total, "   still bus-off 200 ms later", stayed);
    check(passed, total, "   error active after recover", seen.back);
    channel.twai().stop()?;
    Ok(())
}

/// Phases 2 and 3: recovery by itself, and `recover` doing nothing.
fn recovers_by_itself(passed: &mut u32, total: &mut u32) -> anyhow::Result<()> {
    let mut channel = channel(true)?;
    let mut recovered = 0;
    let mut given_up = 0;
    let started = Instant::now();
    for cycle in 0..CYCLES {
        let id = send(&mut channel)?;
        let mut seen = Seen::default();
        seen.take(&mut channel, id, Duration::from_secs(1), |seen| seen.back && seen.outcome.is_some())?;
        if seen.back {
            recovered += 1;
        }
        if seen.given_up_as_bus_off() {
            given_up += 1;
        }
        if !seen.back || !seen.given_up_as_bus_off() {
            log::info!("   cycle {cycle}: {seen:?}");
        }
    }
    log::info!("2. {recovered} of {CYCLES} recovered, {given_up} given up as bus-off, in {} ms", started.elapsed().as_millis());
    check(passed, total, "   each frame given up as bus-off", given_up == CYCLES);
    check(passed, total, "   error active again by itself each time", recovered == CYCLES);

    channel.recover()?;
    let mut seen = Seen::default();
    seen.take(&mut channel, TransmitId(u32::MAX), Duration::from_millis(100), |_| false)?;
    log::info!("3. {seen:?}");
    check(passed, total, "   recover while error active: no change of state", seen.changes == 0);
    channel.twai().stop()?;
    Ok(())
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    log::info!("can-hal-esp-idf auto_recover: {BITRATE} bit/s, no bus");
    let (mut passed, mut total) = (0, 0);
    stays_bus_off(&mut passed, &mut total)?;
    recovers_by_itself(&mut passed, &mut total)?;
    if passed == total {
        log::info!("ok: done: {passed} of {total} passed");
    } else {
        log::error!("FAILED: done: {passed} of {total} passed");
    }
    Ok(())
}
