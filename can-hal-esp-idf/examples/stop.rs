// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Stops the controller straight after a frame finished, again and again, to see that nothing goes on
//! using what stopping freed. When the driver's transmit queue runs dry its interrupt sets a bit in an
//! event group by way of FreeRTOS's timer task, later, and stopping deleted the group under it
//! (espressif/esp-idf#18803, fixed in ESP-IDF v6.1.1). First a spell leaving the timer task time, then one leaving none. Sends a
//! few proprietary frames at the lowest priority; needs another device to acknowledge. After a panic it
//! stays quiet rather than run again on the bus. CAN TX and RX on GPIO 5 and 6, as on M5Stack's Atomic CAN Base; set them with `ESP_TWAI_TX`
//! and `ESP_TWAI_RX` at build time.

use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use can_hal::{CanFrame, ConfirmedTransmit, Event, ReceiveEvents};
use can_hal_esp_idf::{ConfirmedChannel, Mode};
use esp_idf_svc::sys::{esp_reset_reason, esp_reset_reason_t_ESP_RST_PANIC};

mod common;

const SENDS: u32 = 0x1CFF_F2F0;
const ROUNDS: u32 = 500;
/// How long to wait to hear the frame finished.
const WAIT: Duration = Duration::from_millis(100);

/// Sends one frame, waits to hear it finished, and stops the controller `settle` later.
fn round(frame: &CanFrame, settle: Option<Duration>) -> anyhow::Result<()> {
    let twai = Arc::new(common::twai());
    twai.start(250_000, Mode::Normal)?;
    let mut channel = ConfirmedChannel::new(twai.clone(), 1);
    channel.try_transmit(frame).map_err(|e| anyhow::anyhow!("{e}"))?;
    // A wait can end early, as a wake does, so it waits on to its own end.
    let until = Instant::now() + WAIT;
    loop {
        let left = until.saturating_duration_since(Instant::now());
        anyhow::ensure!(!left.is_zero(), "no word of the frame");
        if let Some(Event::Transmitted { .. }) = channel.receive_event_timeout(left)? {
            break;
        }
    }
    if let Some(settle) = settle {
        thread::sleep(settle);
    }
    // The last of the controller: stopped as it is dropped.
    drop(channel);
    drop(twai);
    // Time for the timer task to run what is pending, on whatever is left.
    thread::sleep(Duration::from_millis(3));
    Ok(())
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    // SAFETY: reads why the chip last reset.
    if unsafe { esp_reset_reason() } == esp_reset_reason_t_ESP_RST_PANIC {
        log::error!("reset by a panic: staying off the bus");
    } else {
        let id = can_hal::CanId::new_extended(SENDS).expect("a 29-bit identifier");
        let frame = CanFrame::new(id, &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x08]).expect("8 bytes");
        log::set_max_level(log::LevelFilter::Warn);
        for (name, settle) in [("with time to settle", Some(Duration::from_millis(5))), ("at once", None)] {
            log::warn!("{ROUNDS} rounds, stopping {name}");
            for _ in 0..ROUNDS {
                round(&frame, settle)?;
            }
            log::warn!("{ROUNDS} rounds, stopping {name}: survived");
        }
    }
    loop {
        thread::sleep(Duration::from_mins(1));
    }
}
