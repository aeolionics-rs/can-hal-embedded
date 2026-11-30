// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the confirmed channel of can-hal's [`can_hal::Frame`]s, classic or FD
//! ([`ConfirmedChannel::new_fd`]), for a controller that has CAN FD (the ESP32-S31's), on a real
//! bus that another device acknowledges. Only classic frames go: on a bus of classic controllers
//! an FD frame is answered with error frames, so FD frames are for a bus of FD controllers, and
//! not checked here. It sends standard id 0x7A0, which NMEA 2000 devices ignore, and logs each
//! check as it passes or fails:
//!
//! 1. With room for 4, every data and remote DLC (0 to 15), 8 times over, is each reported sent
//!    once, in the order handed over, at times that never go back, and the statistics count them.
//! 2. With room for 1, a second frame is refused until the first is reported.
//! 3. With room for 2, an abort of the second frame, which the driver has queued, is accepted but
//!    it goes; an abort of the first is reported in its place, before the second.
//! 4. The frames heard meanwhile, and for 3 s after, come as classic frames, none as FD.
//! 5. The error state and counters can be read.
//!
//! A candump on the bus (`candump -8`) shows the frames as they went. CAN TX and RX as the board's
//! configuration has them (`boards/s31-coreboard/config.toml`), or `ESP_TWAI_TX` and `ESP_TWAI_RX`
//! at build time.

use std::sync::Arc;
use std::time::{Duration, Instant};

use can_hal::{BusStatus, CanFrame, CanId, ConfirmedTransmit, Event, Frame, Outcome, ReceiveEvents, Statistics, TransmitId, TryTransmitError};
use can_hal_esp_idf::{ConfirmedChannel, Mode, Twai};

mod common;

const ID: u16 = 0x7A0;
const DATA: [u8; 8] = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
/// How many times the first check sends every DLC.
const ROUNDS: usize = 8;
/// How long to wait for a report before calling it lost.
const WAIT: Duration = Duration::from_secs(2);
/// How long to listen for the bus's other devices.
const LISTEN: Duration = Duration::from_secs(3);

type Channel = ConfirmedChannel<Frame>;

/// A data frame for each DLC from 0 to 15, then a remote frame for each, as can-hal's frames.
fn every_dlc() -> Vec<Frame> {
    let id = CanId::new_standard(ID).expect("an 11-bit identifier");
    let data = (0..=15).map(|dlc: usize| CanFrame::new_with_dlc(id, &DATA[..dlc.min(8)], dlc));
    let remote = (0..=15).map(|dlc| CanFrame::new_remote(id, dlc));
    data.chain(remote).map(|frame| Frame::Can(frame.expect("a classic frame"))).collect()
}

/// What the channel heard while waiting for reports.
#[derive(Default)]
struct Heard {
    classic: usize,
    fd: usize,
}

/// The next transmission's report, counting frames received on the way. A wait can end early, as
/// a wake does (the controller's word of its error state among them), so it waits on to `WAIT`.
fn next_report(channel: &mut Channel, heard: &mut Heard) -> anyhow::Result<(TransmitId, Outcome<Duration>)> {
    let until = Instant::now() + WAIT;
    loop {
        let left = until.saturating_duration_since(Instant::now());
        anyhow::ensure!(!left.is_zero(), "no report within {WAIT:?}");
        match channel.receive_event_timeout(left)? {
            Some(Event::Transmitted { id, outcome }) => return Ok((id, outcome)),
            Some(Event::Received(received)) => match received.frame() {
                Frame::Can(_) => heard.classic += 1,
                Frame::Fd(_) => heard.fd += 1,
            },
            Some(Event::BusStateChanged(state)) => log::info!("the bus state is now {state:?}"),
            Some(other) => log::info!("{other:?}"),
            None => {}
        }
    }
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai());
    twai.start(250_000, Mode::Normal)?;
    let mut heard = Heard::default();
    let results = [
        ("1. in order, each once", in_order(&twai, &mut heard)),
        ("2. refused without room", refused_without_room(&twai, &mut heard)),
        ("3. aborts reported in their place", aborts_in_place(&twai, &mut heard)),
        ("4. frames heard are classic", classic_heard(&twai, &mut heard)),
        ("5. bus state and counters", state_and_counters(&twai)),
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

fn in_order(twai: &Arc<Twai>, heard: &mut Heard) -> anyhow::Result<String> {
    let mut channel = ConfirmedChannel::new_fd(twai.clone(), 4);
    let sent_before = channel.statistics()?.tx_frames.unwrap_or(0);
    let frames: Vec<Frame> = std::iter::repeat_n(every_dlc(), ROUNDS).flatten().collect();
    let mut handed = std::collections::VecDeque::new();
    let (mut next, mut refused, mut reported, mut last_at) = (0, 0u32, 0, Duration::ZERO);
    while reported < frames.len() {
        while next < frames.len() {
            match channel.try_transmit(&frames[next]) {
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
        let (id, outcome) = next_report(&mut channel, heard)?;
        let expected = handed.pop_front();
        anyhow::ensure!(expected == Some(id), "report {reported} was for {id:?}, not {expected:?}");
        let Outcome::Sent(at) = outcome else { anyhow::bail!("frame {reported}: {outcome:?}") };
        anyhow::ensure!(at >= last_at, "frame {reported} at {at:?}, before the last at {last_at:?}");
        last_at = at;
        reported += 1;
    }
    let sent = channel.statistics()?.tx_frames.unwrap_or(0) - sent_before;
    anyhow::ensure!(sent == frames.len() as u64, "the statistics count {sent} sent, not {}", frames.len());
    Ok(format!("{} frames (every data and remote DLC, {ROUNDS} times) sent and reported in order; {refused} refusals while full", frames.len()))
}

fn refused_without_room(twai: &Arc<Twai>, heard: &mut Heard) -> anyhow::Result<String> {
    let mut channel = ConfirmedChannel::new_fd(twai.clone(), 1);
    let frames = every_dlc();
    let first = channel.try_transmit(&frames[12])?;
    anyhow::ensure!(matches!(channel.try_transmit(&frames[28]), Err(TryTransmitError::Full)), "a second frame was taken with room for one");
    let (id, outcome) = next_report(&mut channel, heard)?;
    anyhow::ensure!(id == first && matches!(outcome, Outcome::Sent(_)), "the first frame's report: {id:?} {outcome:?}");
    channel.try_transmit(&frames[28])?;
    let (_, outcome) = next_report(&mut channel, heard)?;
    anyhow::ensure!(matches!(outcome, Outcome::Sent(_)), "the second frame: {outcome:?}");
    Ok("a second frame refused until the first was reported".into())
}

fn aborts_in_place(twai: &Arc<Twai>, heard: &mut Heard) -> anyhow::Result<String> {
    let mut channel = ConfirmedChannel::new_fd(twai.clone(), 2);
    let frames = every_dlc();
    let first = channel.try_transmit(&frames[8])?;
    let second = channel.try_transmit(&frames[15])?;
    // The second is queued behind the first: accepted, but it goes.
    channel.abort(second)?;
    channel.abort(first)?;
    let (a, first_outcome) = next_report(&mut channel, heard)?;
    let (b, second_outcome) = next_report(&mut channel, heard)?;
    anyhow::ensure!((a, b) == (first, second), "reports for {a:?} then {b:?}, not {first:?} then {second:?}");
    anyhow::ensure!(matches!(first_outcome, Outcome::Aborted(_) | Outcome::Sent(_)), "the first: {first_outcome:?}");
    anyhow::ensure!(matches!(second_outcome, Outcome::Sent(_)), "the second, queued behind it: {second_outcome:?}");
    Ok(format!("the first reported {first_outcome:?}, then the second {second_outcome:?}"))
}

/// Listens for [`LISTEN`] as well, as the checks above take a fraction of a second, and the bus's
/// other devices may say nothing in that time.
fn classic_heard(twai: &Arc<Twai>, heard: &mut Heard) -> anyhow::Result<String> {
    let mut channel = ConfirmedChannel::new_fd(twai.clone(), 1);
    let until = Instant::now() + LISTEN;
    while let Some(left) = until.checked_duration_since(Instant::now()).filter(|left| !left.is_zero()) {
        if let Some(Event::Received(received)) = channel.receive_event_timeout(left)? {
            match received.frame() {
                Frame::Can(_) => heard.classic += 1,
                Frame::Fd(_) => heard.fd += 1,
            }
        }
    }
    anyhow::ensure!(heard.classic > 0, "no frames heard from the bus in {LISTEN:?}");
    anyhow::ensure!(heard.fd == 0, "{} FD frames heard on a classic bus", heard.fd);
    Ok(format!("{} classic frames heard from the bus, none FD", heard.classic))
}

fn state_and_counters(twai: &Arc<Twai>) -> anyhow::Result<String> {
    let channel = ConfirmedChannel::new_fd(twai.clone(), 1);
    let state = channel.bus_state()?;
    let counters = channel.error_counters()?;
    let statistics = channel.statistics()?;
    Ok(format!("{state:?}, {counters:?}, {statistics:?}"))
}
