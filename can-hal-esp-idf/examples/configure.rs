// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Starting and restarting the controller ([`Twai::reconfigure`](can_hal_esp_idf::Twai::reconfigure), then `start`),
//! with the confirmed channel across it, on a live bus: a controller that starts stopped, a bitrate
//! it can't run (which never reaches the bus), frames seen home before a restart, as a sender
//! changing settings waits for their reports, and one left in the controller when it stops, which
//! the channel reports unconfirmed at once rather than say it was sent. Sends a few frames of a
//! proprietary PGN, ends listening, and parks.

use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Failure, Outcome, ReceiveEvents, TransmitId, TryTransmitError};
use can_hal_esp_idf::{Config, ConfirmedChannel, Frame, Mode, Twai};
use esp_idf_svc::sys::EspError;

mod common;

const SENDS: u32 = 0x1CFF_F2F0;
const BITRATE: u32 = 250_000;
/// Too slow for the controller's clock: the driver refuses it before anything is enabled.
const IMPOSSIBLE: u32 = 1;

/// The reports of the frames handed over, until there are `count`, or 2 s go by.
fn reports(channel: &mut ConfirmedChannel, count: usize) -> anyhow::Result<Vec<(TransmitId, Outcome<Duration>)>> {
    let until = Instant::now() + Duration::from_secs(2);
    let mut reports = Vec::new();
    while reports.len() < count {
        let left = until.saturating_duration_since(Instant::now());
        anyhow::ensure!(!left.is_zero(), "{} of {count} reports after 2 s", reports.len());
        if let Some(Event::Transmitted { id, outcome }) = channel.receive_event_timeout(left)? {
            reports.push((id, outcome));
        }
    }
    Ok(reports)
}

/// Sets the controller up with `config` and starts it.
fn restart(twai: &Twai, config: Config) -> Result<(), EspError> {
    twai.reconfigure(config)?;
    twai.start()
}

fn check(what: &str, good: bool) {
    if good {
        log::info!("ok: {what}");
    } else {
        log::error!("FAILED: {what}");
    }
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    // Time for the USB console to come back after the reset.
    thread::sleep(Duration::from_secs(3));
    let id = CanId::new_extended(SENDS).expect("a 29-bit identifier");
    let frame = CanFrame::new(id, &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x08]).expect("8 bytes");
    let twai = Arc::new(common::twai());
    check("stopped at first", !twai.status().running && twai.status().state.is_none());
    check("refuses a frame stopped", twai.send(&Frame::from(&frame), 0).is_err());
    check("abort claims nothing, stopped", !twai.abort());
    check("retry refused, stopped", twai.retry(0).is_err());
    check("recovery refused, stopped", twai.recover().is_err());

    let listen = Config::new(BITRATE).with_mode(Mode::ListenOnly);
    let impossible = Config::new(IMPOSSIBLE).with_mode(Mode::ListenOnly);
    let result = restart(&twai, impossible);
    log::info!("first start at an impossible bitrate: {result:?}");
    check("fails, and stays stopped", result.is_err() && !twai.status().running);

    let result = restart(&twai, listen);
    check("starts from stopped", result.is_ok() && twai.is_running_as(BITRATE, Mode::ListenOnly));

    check("started already", twai.start().is_ok() && twai.is_running_as(BITRATE, Mode::ListenOnly));

    let result = restart(&twai, impossible);
    log::info!("restart at an impossible bitrate: {result:?}");
    check("fails, and goes back to how it ran", result.is_err() && twai.is_running_as(BITRATE, Mode::ListenOnly));

    let result = restart(&twai, Config::new(BITRATE));
    check("normal", result.is_ok() && twai.is_running_as(BITRATE, Mode::Normal));

    let mut channel = ConfirmedChannel::new(twai.clone(), 3);
    let handed: Vec<TransmitId> = (0..3).map(|_| channel.try_transmit(&frame)).collect::<Result<_, _>>().map_err(|e| anyhow::anyhow!("{e}"))?;
    // A sender changing settings waits for its frames' reports first.
    let seen = reports(&mut channel, 3)?;
    log::info!("frames in the controller before a restart: {seen:?}");
    let sent = seen.iter().map(|(id, _)| *id).collect::<Vec<_>>() == handed && seen.iter().all(|(_, outcome)| matches!(outcome, Outcome::Sent(_)));
    check("those it had, sent and reported in order, first", sent);
    check("restarts listening", restart(&twai, listen).is_ok());
    // Room, though listening it can't send: the driver refuses the frame, not the channel.
    check("room after it", !matches!(channel.try_transmit(&frame), Err(TryTransmitError::Full)));

    restart(&twai, Config::new(BITRATE))?;
    let mut channel = ConfirmedChannel::new(twai.clone(), 1);
    let left = channel.try_transmit(&frame).map_err(|e| anyhow::anyhow!("{e}"))?;
    // As if it never finished, as a frame nobody acknowledges doesn't.
    twai.stop()?;
    restart(&twai, listen)?;
    let seen = reports(&mut channel, 1)?;
    log::info!("a frame that won't finish: {seen:?}");
    check("given up on, not said to be sent", seen == [(left, Outcome::Failed(Failure::Unconfirmed))]);

    log::info!("{:?}", twai.status());
    log::info!("done: parked, listening");
    loop {
        thread::sleep(Duration::from_secs(1));
    }
}
