// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! How fast the controller sends back to back: keeps it supplied with frames of one fixed content,
//! proprietary and at the lowest priority so that every other device still gets the bus, for a spell
//! with all its transmit slots and then a spell with one, and logs the rate of each. Watch from another
//! device (`candump -H -t a can0,1CFFF2F0:1FFFFFFF`). It then leaves the bus and waits, so that it
//! doesn't run again by itself. Needs another device to acknowledge. CAN TX and RX on GPIO 5 and 6, as
//! on M5Stack's Atomic CAN Base; set them with `ESP_TWAI_TX` and `ESP_TWAI_RX` at build time.

use std::sync::Arc;
use std::thread;
use std::time::Duration;

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents, TryTransmitError};
use can_hal_esp_idf::{ConfirmedChannel, Mode, TX_SLOTS, Twai, now_us};

mod common;

const SENDS: u32 = 0x1CFF_F2F0;
const SPELL_US: u64 = 15_000_000;
/// Between the spells, to tell them apart on the bus.
const BREAK: Duration = Duration::from_secs(3);

/// Sends for a spell with room for `room` frames at once; returns the frames sent, and the rate.
fn spell(twai: &Arc<Twai>, room: usize) -> anyhow::Result<(u64, f64)> {
    let id = CanId::new_extended(SENDS).expect("a 29-bit identifier");
    let frame = CanFrame::new(id, &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x08]).expect("8 bytes");
    let mut channel = ConfirmedChannel::new(twai.clone(), room);
    let started = now_us();
    let mut sent = 0;
    while now_us() - started < SPELL_US {
        loop {
            match channel.try_transmit(&frame) {
                Ok(_) => {}
                Err(TryTransmitError::Full) => break,
                Err(e) => anyhow::bail!("{e}"),
            }
        }
        if let Some(Event::Transmitted { outcome: Outcome::Sent(_), .. }) = channel.receive_event_timeout(Duration::from_millis(5))? {
            sent += 1;
        }
    }
    #[expect(clippy::cast_precision_loss, reason = "counts and times far below f64's precision")]
    let rate = sent as f64 / ((now_us() - started) as f64 / 1e6);
    Ok((sent, rate))
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai());
    twai.start(250_000, Mode::Normal)?;
    thread::sleep(BREAK);
    let (sent, rate) = spell(&twai, TX_SLOTS)?;
    log::info!("all slots: {sent} frames sent, {rate:.0} a second");
    thread::sleep(BREAK);
    let (sent, rate) = spell(&twai, 1)?;
    log::info!("one at a time: {sent} frames sent, {rate:.0} a second");
    log::info!("{:?}", twai.status());
    drop(twai);
    log::info!("off the bus");
    loop {
        thread::sleep(Duration::from_mins(1));
    }
}
