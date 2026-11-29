// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks on a real bus that a frame the controller is waiting to send can be taken back. Another
//! device has to keep the bus busy (`cangen can0 -g 0 -e -I 0CFFF0FD -L 8 -D r`): just after hearing
//! one of its frames, while the next is on the wire, this hands the confirmed channel a frame, and
//! asks for every other one back at once. Watch the bus (`candump can0,1CFFF100:1FFFFF00`): the
//! frames taken back have an odd last byte in their id, and none should appear; all the others
//! should. It logs what the channel reported of each kind: on an ESP32-S3 an aborted frame is
//! reported `Aborted(Confirmed)` when the controller was seen to withdraw it before it started, and
//! otherwise `Aborted(Unconfirmed)`, as it says it finished either way; on an ESP32-S31
//! `Aborted(Confirmed)`, or `Sent` if it went. CAN TX and RX on GPIO 5 and 6, as on M5Stack's Atomic
//! CAN Base; set them with `ESP_TWAI_TX` and `ESP_TWAI_RX` at build time.

use std::sync::Arc;
use std::time::{Duration, Instant};

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents};
use can_hal_esp_idf::{ConfirmedChannel, Mode, now_us};

mod common;

/// How long after hearing a frame the next is surely on the wire, in microseconds.
const INTO_THE_NEXT_US: u64 = 150;
const BASE_ID: u32 = 0x1CFF_F100;
/// How long to wait for a frame's report.
const WAIT: Duration = Duration::from_secs(2);

/// What the channel reported of the frames of one kind.
#[derive(Debug, Default)]
struct Kind {
    handed: u32,
    sent: u32,
    aborted: u32,
    failed: u32,
    longest_us: u64,
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai());
    twai.start(250_000, Mode::Normal)?;
    // One at a time: only the frame in the controller's buffer can be taken back.
    let mut channel = ConfirmedChannel::new(twai.clone(), 1);
    let mut kept = Kind::default();
    let mut withdrawn = Kind::default();
    for round in 0u32.. {
        // Hear a frame: the bus is in use.
        while !matches!(channel.receive_event_timeout(Duration::from_secs(1))?, Some(Event::Received(_))) {}
        let heard = now_us();
        while now_us() - heard < INTO_THE_NEXT_US {}
        let take_back = round % 2 == 1;
        let id = CanId::new_extended(BASE_ID | (round & 0xFF)).expect("a 29-bit identifier");
        let frame = CanFrame::new(id, &round.to_le_bytes()).expect("4 bytes");
        let handed = channel.try_transmit(&frame).map_err(|e| anyhow::anyhow!("round {round}: {e}"))?;
        let handed_at = now_us();
        if take_back {
            channel.abort(handed).map_err(|e| anyhow::anyhow!("round {round}: {e}"))?;
        }
        let kind = if take_back { &mut withdrawn } else { &mut kept };
        kind.handed += 1;
        // Until the channel reports the frame, passing over those heard; a wait can end early.
        let until = Instant::now() + WAIT;
        let outcome = loop {
            let left = until.saturating_duration_since(Instant::now());
            anyhow::ensure!(!left.is_zero(), "round {round}: no word of the frame: {:?}", twai.status());
            if let Some(Event::Transmitted { id, outcome }) = channel.receive_event_timeout(left)?
                && id == handed
            {
                break outcome;
            }
        };
        match outcome {
            Outcome::Sent(at) => {
                kind.sent += 1;
                let at_us = u64::try_from(at.as_micros()).unwrap_or(u64::MAX);
                kind.longest_us = kind.longest_us.max(at_us.saturating_sub(handed_at));
            }
            Outcome::Aborted(_) => kind.aborted += 1,
            Outcome::Failed(_) => kind.failed += 1,
        }
        if round % 200 == 199 {
            log::info!("{} rounds; kept {kept:?}; taken back {withdrawn:?}", round + 1);
        }
    }
    Ok(())
}
