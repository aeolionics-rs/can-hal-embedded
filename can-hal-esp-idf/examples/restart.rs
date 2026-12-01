// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Restarts the controller again and again with frames in flight, as a change of mode under traffic
//! does, and then stops it the same way, to see that nothing is left using what the driver freed, and
//! that each frame is reported once: sent, or unconfirmed if the restart abandoned it. Sends
//! proprietary frames at the lowest priority; needs another device to acknowledge. It waits at the end, so
//! that it doesn't run again by itself. CAN TX and RX on GPIO 5 and 6, as on M5Stack's Atomic CAN Base;
//! set them with `ESP_TWAI_TX` and `ESP_TWAI_RX` at build time.

use std::sync::Arc;
use std::thread;
use std::time::Duration;

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Failure, Outcome, ReceiveEvents};
use can_hal_esp_idf::{Config, ConfirmedChannel, Mode, TX_SLOTS, Twai};

mod common;

const SENDS: u32 = 0x1CFF_F2F0;
const RESTARTS: u32 = 200;

/// A channel over `twai` with every transmit slot given a frame.
fn in_flight(twai: &Arc<Twai>, frame: &CanFrame) -> anyhow::Result<ConfirmedChannel> {
    let mut channel = ConfirmedChannel::new(twai.clone(), TX_SLOTS);
    for _ in 0..TX_SLOTS {
        channel.try_transmit(frame).map_err(|e| anyhow::anyhow!("{e}"))?;
    }
    Ok(channel)
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai());
    twai.start()?;
    let id = CanId::new_extended(SENDS).expect("a 29-bit identifier");
    let frame = CanFrame::new(id, &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x08]).expect("8 bytes");
    let (mut sent, mut abandoned, mut wrong) = (0, 0, 0);
    for restart in 0..RESTARTS {
        // The frames the restart abandons are reported as such, at once.
        let mut channel = in_flight(&twai, &frame)?;
        thread::sleep(Duration::from_millis(2));
        twai.reconfigure(Config::new(250_000).with_mode(Mode::ListenOnly))?;
        twai.start()?;
        twai.reconfigure(Config::new(250_000))?;
        twai.start()?;
        let mut reports = 0;
        while let Some(event) = channel.try_receive_event()? {
            match event {
                Event::Transmitted { outcome: Outcome::Sent(_), .. } => sent += 1,
                Event::Transmitted {
                    outcome: Outcome::Failed(Failure::Unconfirmed),
                    ..
                } => abandoned += 1,
                Event::Transmitted { outcome, .. } => {
                    log::error!("restart {restart}: reported {outcome:?}");
                    wrong += 1;
                }
                _ => continue,
            }
            reports += 1;
        }
        if reports != TX_SLOTS {
            log::error!("FAILED: restart {restart}: {reports} reports of {TX_SLOTS} frames");
            wrong += 1;
        }
        if restart % 50 == 0 {
            log::info!("restart {restart}: {:?}", twai.status().state);
        }
    }
    log::info!("{RESTARTS} restarts with frames in flight: {sent} sent, {abandoned} abandoned, {wrong} wrong; {:?}", twai.status());
    if wrong == 0 {
        log::info!("ok: every frame reported once");
    }
    thread::sleep(Duration::from_secs(5));
    let channel = in_flight(&twai, &frame)?;
    thread::sleep(Duration::from_millis(2));
    // The last of the controller: stopped as it is dropped.
    drop(channel);
    drop(twai);
    log::info!("stopped with frames in flight");
    loop {
        thread::sleep(Duration::from_secs(5));
        log::info!("still here");
    }
}
