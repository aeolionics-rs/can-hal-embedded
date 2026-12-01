// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks what ends the confirmed channel's waits early ([`Twai::wake`]), on a quiet channel: one
//! listening, its filter passing an identifier nobody sends. Logs each check as it passes or fails:
//!
//! 1. Nothing to read: a wait of 300 ms takes 300 ms.
//! 2. Another thread wakes the reader 100 ms into a wait of 2 s: it ends then, with nothing.
//! 3. A wake while the reader isn't waiting, then a read that doesn't wait: the read finds
//!    nothing, and the wake is kept, so the next wait ends at once.
//! 4. That wake is spent: the wait after it takes its full 300 ms.
//! 5. Many wakes at once, as an executor's waker gives: one early end, then full waits again.
//!
//! Sends nothing, and listens only. CAN TX and RX on GPIO 5 and 6, as on M5Stack's Atomic CAN Base;
//! set them with `ESP_TWAI_TX` and `ESP_TWAI_RX` at build time.

use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use can_hal::{CanId, Filter, ReceiveEvents};
use can_hal_esp_idf::{Config, ConfirmedChannel, Mode, Twai};

mod common;

const BITRATE: u32 = 250_000;
/// An identifier nobody on the bus sends, so nothing passes the filter.
const NOBODY: u32 = 0x1FFF_FFFF;

/// How long a wait of `timeout` took, and whether it ended with nothing.
fn wait(channel: &mut ConfirmedChannel, timeout: Duration) -> anyhow::Result<(Duration, bool)> {
    let start = Instant::now();
    let event = channel.receive_event_timeout(timeout)?;
    Ok((start.elapsed(), event.is_none()))
}

fn check(passed: &mut u32, what: &str, good: bool, took: Duration) {
    if good {
        *passed += 1;
        log::info!("ok: {what} ({took:?})");
    } else {
        log::error!("FAILED: {what} ({took:?})");
    }
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    // Time for the USB console to come back after the reset.
    thread::sleep(Duration::from_secs(3));
    let nobody = Filter::new(CanId::new_extended(NOBODY).expect("29 bits"), 0x1FFF_FFFF);
    let config = Config::new(BITRATE).with_mode(Mode::ListenOnly).with_filters(std::slice::from_ref(&nobody))?;
    let twai: Arc<Twai> = Arc::new(common::twai_with(config));
    twai.start()?;
    let mut channel = ConfirmedChannel::new(twai.clone(), 1);
    let short = Duration::from_millis(300);
    let mut passed = 0;

    let (took, empty) = wait(&mut channel, short)?;
    check(&mut passed, "1. a quiet wait runs its full time", empty && took >= Duration::from_millis(290), took);

    let other = twai.clone();
    let thread = thread::spawn(move || {
        thread::sleep(Duration::from_millis(100));
        other.wake();
    });
    let (took, empty) = wait(&mut channel, Duration::from_secs(2))?;
    let _ = thread.join();
    check(&mut passed, "2. another thread's wake ends a wait early", empty && took >= Duration::from_millis(90) && took < Duration::from_millis(400), took);

    twai.wake();
    let read = channel.try_receive_event()?;
    let (took, empty) = wait(&mut channel, Duration::from_secs(2))?;
    check(&mut passed, "3. a read that doesn't wait keeps the wake for the next wait", read.is_none() && empty && took < Duration::from_millis(50), took);

    let (took, empty) = wait(&mut channel, short)?;
    check(&mut passed, "4. the wake is spent: the next wait runs its full time", empty && took >= Duration::from_millis(290), took);

    for _ in 0..20 {
        twai.wake();
    }
    let (first, first_empty) = wait(&mut channel, Duration::from_secs(2))?;
    let (then, then_empty) = wait(&mut channel, short)?;
    check(
        &mut passed,
        "5. many wakes end one wait, then waits run their full time",
        first_empty && first < Duration::from_millis(50) && then_empty && then >= Duration::from_millis(290),
        first + then,
    );

    log::info!("done: {passed} of 5 passed");
    loop {
        thread::sleep(Duration::from_secs(5));
    }
}
