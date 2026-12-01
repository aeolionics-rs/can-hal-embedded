// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Sends frames to itself in self-test loopback, needing no other device on the bus, and logs
//! what comes back and when the controller sent each, through the confirmed channel. CAN TX and RX
//! on GPIO 5 and 6, as on M5Stack's Atomic CAN Base; set them with `ESP_TWAI_TX` and `ESP_TWAI_RX`
//! at build time. The same pin for both needs no transceiver.

use std::collections::VecDeque;
use std::sync::Arc;
use std::time::{Duration, Instant};

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents, TryTransmitError};
use can_hal_esp_idf::{Config, ConfirmedChannel, Mode, TX_SLOTS};

mod common;

/// How long it may take, all told.
const LIMIT: Duration = Duration::from_secs(5);

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai_with(Config::new(250_000).with_mode(Mode::Loopback)));
    twai.start()?;
    let mut channel = ConfirmedChannel::new(twai.clone(), TX_SLOTS);
    let frames: Vec<CanFrame> = (0u8..8).map(|i| CanFrame::new(CanId::new_extended(0x18EA_FF00 | u32::from(i)).expect("29 bits"), &[i; 8]).expect("8 bytes")).collect();
    let (mut next, mut handed) = (0, VecDeque::new());
    let started = Instant::now();
    while (next < frames.len() || !handed.is_empty()) && started.elapsed() < LIMIT {
        while next < frames.len() {
            match channel.try_transmit(&frames[next]) {
                Ok(id) => {
                    handed.push_back((id, next));
                    next += 1;
                }
                Err(TryTransmitError::Full) => break,
                Err(e) => anyhow::bail!("frame {next}: {e}"),
            }
        }
        match channel.receive_event_timeout(Duration::from_millis(500))? {
            Some(Event::Received(heard)) => log::info!("heard {:?} at {:?}", heard.frame(), heard.timestamp()),
            Some(Event::Transmitted { id, outcome }) => {
                let n = handed.iter().position(|(handed, _)| *handed == id).and_then(|at| handed.remove(at));
                match (n, outcome) {
                    (Some((_, n)), Outcome::Sent(at)) => log::info!("sent #{n} at {at:?}"),
                    (n, outcome) => log::warn!("#{:?}: {outcome:?}", n.map(|(_, n)| n)),
                }
            }
            Some(Event::BusStateChanged(state)) => log::info!("the bus state is now {state:?}"),
            Some(other) => log::info!("{other:?}"),
            None => {}
        }
    }
    // The last frames heard back, after the last report.
    while let Some(Event::Received(heard)) = channel.receive_event_timeout(Duration::from_millis(100))? {
        log::info!("heard {:?} at {:?}", heard.frame(), heard.timestamp());
    }
    log::info!("{:?}", twai.status());
    Ok(())
}
