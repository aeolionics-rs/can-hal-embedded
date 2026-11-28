// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Restarts the controller again and again with frames in flight, as a change of mode under traffic
//! does, and then stops it the same way, to see that nothing is left using what the driver freed. Sends
//! proprietary frames at the lowest priority; needs another device to acknowledge. It waits at the end, so
//! that it doesn't run again by itself. CAN TX and RX on GPIO 5 and 6, as on M5Stack's Atomic CAN Base;
//! set them with `ESP_TWAI_TX` and `ESP_TWAI_RX` at build time.

use std::sync::Arc;
use std::thread;
use std::time::Duration;

use can_hal::{CanFrame, CanId, ConfirmedTransmit};
use can_hal_esp_idf::{ConfirmedChannel, Mode, TX_SLOTS, Twai};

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
    twai.start(250_000, Mode::Normal)?;
    let id = CanId::new_extended(SENDS).expect("a 29-bit identifier");
    let frame = CanFrame::new(id, &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x08]).expect("8 bytes");
    for restart in 0..RESTARTS {
        // Its frames are abandoned by the restart, and the channel with them.
        let _channel = in_flight(&twai, &frame)?;
        thread::sleep(Duration::from_millis(2));
        twai.reconfigure(250_000, Mode::ListenOnly)?;
        twai.reconfigure(250_000, Mode::Normal)?;
        if restart % 50 == 0 {
            log::info!("restart {restart}: {:?}", twai.status().state);
        }
    }
    log::info!("{RESTARTS} restarts with frames in flight; {:?}", twai.status());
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
