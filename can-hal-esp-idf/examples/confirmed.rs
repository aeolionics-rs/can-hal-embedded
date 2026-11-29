// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the confirmed channel ([`ConfirmedChannel`]) on a real bus, which another device has to
//! acknowledge. It sends proprietary frames from address 0xFD (`1CFFF1FD`, priority 7, PGN
//! 65521), and logs each check as it passes or fails:
//!
//! 1. With room for 4, a run of frames is each reported sent once, in the order handed over, at
//!    times that never go back, and the statistics count them.
//! 2. With room for 1, a second frame is refused until the first is reported.
//! 3. With room for 2, an abort of the second frame, which the driver has queued, is accepted but
//!    it goes; an abort of the first is reported in its place, before the second: on an ESP32-S3,
//!    as an unconfirmed abort, as with a frame behind it the controller can't say which it
//!    withdrew.
//! 4. The error state and counters can be read.
//!
//! CAN TX and RX on GPIO 5 and 6, as on M5Stack's Atomic CAN Base; set them with `ESP_TWAI_TX`
//! and `ESP_TWAI_RX` at build time.

use std::sync::Arc;
use std::time::{Duration, Instant};

use can_hal::{BusStatus, CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents, Statistics, TransmitId, TryTransmitError};
use can_hal_esp_idf::{ConfirmedChannel, Mode};

mod common;

const ID: u32 = 0x1CFF_F1FD;
/// How many frames the first check sends.
const RUN: u32 = 1000;
/// How long to wait for a report before calling it lost.
const WAIT: Duration = Duration::from_secs(2);

fn frame(n: u32) -> CanFrame {
    CanFrame::new(CanId::new_extended(ID).expect("a 29-bit identifier"), &n.to_le_bytes()).expect("4 bytes")
}

/// The next transmission's report, passing over frames received. A wait can end early, as a wake
/// does (the controller's word of its error state among them), so it waits on to `WAIT`.
fn next_report(channel: &mut ConfirmedChannel) -> anyhow::Result<(TransmitId, Outcome<Duration>)> {
    let until = Instant::now() + WAIT;
    loop {
        let left = until.saturating_duration_since(Instant::now());
        anyhow::ensure!(!left.is_zero(), "no report within {WAIT:?}");
        match channel.receive_event_timeout(left)? {
            Some(Event::Transmitted { id, outcome }) => return Ok((id, outcome)),
            Some(Event::BusStateChanged(state)) => log::info!("the bus state is now {state:?}"),
            Some(Event::Received(_)) | None => {}
            other => log::info!("{other:?}"),
        }
    }
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai());
    twai.start(250_000, Mode::Normal)?;
    let results = [
        ("1. in order, each once", in_order(&twai)),
        ("2. refused without room", refused_without_room(&twai)),
        ("3. aborts reported in their place", aborts_in_place(&twai)),
        ("4. bus state and counters", state_and_counters(&twai)),
    ];
    let mut failed = 0;
    for (name, result) in &results {
        match result {
            Ok(said) => log::info!("PASS {name}: {said}"),
            Err(e) => {
                failed += 1;
                log::error!("FAIL {name}: {e:#}");
            }
        }
    }
    log::info!("done: {} of {} passed", results.len() - failed, results.len());
    Ok(())
}

fn in_order(twai: &Arc<can_hal_esp_idf::Twai>) -> anyhow::Result<String> {
    let mut channel = ConfirmedChannel::new(twai.clone(), 4);
    let sent_before = channel.statistics()?.tx_frames.unwrap_or(0);
    let mut handed = std::collections::VecDeque::new();
    let (mut next, mut refused, mut reported, mut last_at) = (0, 0u32, 0, Duration::ZERO);
    while reported < RUN {
        while next < RUN {
            match channel.try_transmit(&frame(next)) {
                Ok(id) => {
                    handed.push_back(id);
                    next += 1;
                }
                Err(TryTransmitError::Full) => {
                    refused += 1;
                    break;
                }
                Err(e) => anyhow::bail!("frame {next}: {e}"),
            }
        }
        let (id, outcome) = next_report(&mut channel)?;
        let expected = handed.pop_front();
        anyhow::ensure!(expected == Some(id), "report {reported} was for {id:?}, not {expected:?}");
        let Outcome::Sent(at) = outcome else { anyhow::bail!("frame {reported}: {outcome:?}") };
        anyhow::ensure!(at >= last_at, "frame {reported} at {at:?}, before the last at {last_at:?}");
        last_at = at;
        reported += 1;
    }
    let sent = channel.statistics()?.tx_frames.unwrap_or(0) - sent_before;
    anyhow::ensure!(sent == u64::from(RUN), "the statistics count {sent} sent, not {RUN}");
    Ok(format!("{RUN} frames sent and reported in order; {refused} refusals while full"))
}

fn refused_without_room(twai: &Arc<can_hal_esp_idf::Twai>) -> anyhow::Result<String> {
    let mut channel = ConfirmedChannel::new(twai.clone(), 1);
    let first = channel.try_transmit(&frame(1))?;
    anyhow::ensure!(matches!(channel.try_transmit(&frame(2)), Err(TryTransmitError::Full)), "a second frame was taken with room for one");
    let (id, outcome) = next_report(&mut channel)?;
    anyhow::ensure!(id == first && matches!(outcome, Outcome::Sent(_)), "the first frame's report: {id:?} {outcome:?}");
    channel.try_transmit(&frame(2))?;
    let (_, outcome) = next_report(&mut channel)?;
    anyhow::ensure!(matches!(outcome, Outcome::Sent(_)), "the second frame: {outcome:?}");
    Ok("a second frame refused until the first was reported".into())
}

fn aborts_in_place(twai: &Arc<can_hal_esp_idf::Twai>) -> anyhow::Result<String> {
    let mut channel = ConfirmedChannel::new(twai.clone(), 2);
    let first = channel.try_transmit(&frame(1))?;
    let second = channel.try_transmit(&frame(2))?;
    // The second is queued behind the first: accepted, but it goes.
    channel.abort(second)?;
    channel.abort(first)?;
    let (a, first_outcome) = next_report(&mut channel)?;
    let (b, second_outcome) = next_report(&mut channel)?;
    anyhow::ensure!((a, b) == (first, second), "reports for {a:?} then {b:?}, not {first:?} then {second:?}");
    anyhow::ensure!(matches!(first_outcome, Outcome::Aborted(_) | Outcome::Sent(_)), "the first: {first_outcome:?}");
    anyhow::ensure!(matches!(second_outcome, Outcome::Sent(_)), "the second, queued behind it: {second_outcome:?}");
    Ok(format!("the first reported {first_outcome:?}, then the second {second_outcome:?}"))
}

fn state_and_counters(twai: &Arc<can_hal_esp_idf::Twai>) -> anyhow::Result<String> {
    let channel = ConfirmedChannel::new(twai.clone(), 1);
    let state = channel.bus_state()?;
    let counters = channel.error_counters()?;
    let statistics = channel.statistics()?;
    Ok(format!("{state:?}, {counters:?}, {statistics:?}"))
}
