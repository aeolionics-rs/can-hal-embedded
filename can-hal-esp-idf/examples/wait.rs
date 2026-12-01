// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the confirmed channel's async wait ([`AsyncReceiveEvents`]) on the crate's executor, in
//! self-test loopback, where the controller hears its own frames and needs no other device. Logs
//! each check as it passes or fails:
//!
//! 1. Nothing to read: a wait raced against a timer of 200 ms loses, and is dropped.
//! 2. A frame handed over after that: the next wait ends at once, and leaves the events where
//!    `try_receive_event` takes them, the frame heard back and its report.
//! 3. `next_event` takes the events of a second frame, in their order, without a wait between.
//!
//! Build with `ESP_TWAI_TX` and `ESP_TWAI_RX` the same free pin (GPIO 7 on an `AtomS3` Lite) to
//! keep off any bus: the controller then hears itself with no transceiver.

use std::future::Future;
use std::pin::pin;
use std::sync::Arc;
use std::task::Poll;
use std::time::Duration;

use can_hal::{AsyncReceiveEvents, CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents};
use can_hal_esp_idf::executor::{Timer, block_on};
use can_hal_esp_idf::{Config, ConfirmedChannel, Mode, now_us};

mod common;

const BITRATE: u32 = 250_000;

fn frame(byte: u8) -> CanFrame {
    CanFrame::new(CanId::new_standard(0x123).expect("a standard id"), &[byte]).expect("1 byte")
}

/// Whether `wait` ends within `timeout`: a race against a timer, as a `select` runs one, the wait
/// dropped if the timer wins.
fn within<W: Future>(twai: &Arc<can_hal_esp_idf::Twai>, timeout: Duration, wait: W) -> bool {
    let timer = Timer::default();
    let until = Duration::from_micros(now_us()) + timeout;
    let mut wait = pin!(wait);
    block_on(
        twai,
        &timer,
        std::future::poll_fn(|cx| {
            if wait.as_mut().poll(cx).is_ready() {
                return Poll::Ready(true);
            }
            if Duration::from_micros(now_us()) >= until {
                return Poll::Ready(false);
            }
            timer.wake_at(until);
            Poll::Pending
        }),
    )
}

fn check(passed: &mut u32, total: &mut u32, what: &str, good: bool) {
    *total += 1;
    if good {
        *passed += 1;
        log::info!("ok: {what}");
    } else {
        log::error!("FAILED: {what}");
    }
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai_with(Config::new(BITRATE).with_mode(Mode::Loopback)));
    twai.start()?;
    let mut channel = ConfirmedChannel::new(twai.clone(), 1);
    let (mut passed, mut total) = (0, 0);

    let quiet = within(&twai, Duration::from_millis(200), channel.wait_event());
    check(&mut passed, &mut total, "1. nothing to read: the wait loses to the timer", !quiet);

    let first = channel.try_transmit(&frame(0xA1)).map_err(|e| anyhow::anyhow!("{e:?}"))?;
    let ended = within(&twai, Duration::from_millis(200), channel.wait_event());
    let mut events = Vec::new();
    while let Some(event) = channel.try_receive_event()? {
        events.push(event);
    }
    log::info!("2. {events:?}");
    let heard = events.iter().any(|event| matches!(event, Event::Received(heard) if heard.frame().data() == [0xA1]));
    let sent = events.iter().any(|event| matches!(event, Event::Transmitted { id, outcome: Outcome::Sent(_) } if *id == first));
    check(&mut passed, &mut total, "2. a frame after it: the wait ends, the events left to take", ended && heard && sent);

    let second = channel.try_transmit(&frame(0xA2)).map_err(|e| anyhow::anyhow!("{e:?}"))?;
    let timer = Timer::default();
    let a = block_on(&twai, &timer, channel.next_event())?;
    let b = block_on(&twai, &timer, channel.next_event())?;
    log::info!("3. {a:?}, then {b:?}");
    let in_order = matches!(&a, Event::Received(heard) if heard.frame().data() == [0xA2]) && matches!(b, Event::Transmitted { id, outcome: Outcome::Sent(_) } if id == second);
    check(&mut passed, &mut total, "3. next_event takes the frame heard back, then its report", in_order);

    twai.stop()?;
    if passed == total {
        log::info!("ok: done: {passed} of {total} passed");
    } else {
        log::error!("FAILED: done: {passed} of {total} passed");
    }
    Ok(())
}
