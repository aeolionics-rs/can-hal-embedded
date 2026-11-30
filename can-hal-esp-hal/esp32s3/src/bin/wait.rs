// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The TWAI channel's async wait ([`AsyncReceiveEvents`]) on an ESP32-S3, with
//! no bus and no transceiver: TX and RX on one pin, self-test mode with self
//! reception, as in `selftest` and on its pin: GPIO4, or
//! `ESP_TWAI_SELFTEST_PIN` at build time (7 on an `AtomS3` Lite, where GPIO4
//! carries no frame). A waker of its own counts how often the
//! interrupt handler wakes the waiting task, so no executor is needed. Prints
//! each check as it passes or fails:
//!
//! 1. Nothing queued: the wait is pending, and nothing wakes it in 100 ms; it
//!    is dropped.
//! 2. A frame handed over, then a wait: pending at first, woken by the
//!    interrupt once the frame is done, then ready, leaving its report and the
//!    frame heard back to take.
//! 3. `next_event` takes a second frame's events, its report and the frame
//!    heard back, one at a time (a node hearing its own frame may report it in
//!    either order).

#![no_std]
#![no_main]

use core::future::Future;
use core::pin::pin;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};

use can_hal::{AsyncReceiveEvents, CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_s3::{EspClock, SELFTEST_PIN};
use esp_backtrace as _;
use esp_hal::gpio::AnyPin;
use esp_hal::time::{Duration, Instant};
use esp_hal::twai::{BaudRate, TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

static STATE: State<EspClock, 16> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

/// How often the waker was woken.
static WAKES: AtomicU32 = AtomicU32::new(0);

fn waker() -> Waker {
    const VTABLE: RawWakerVTable = RawWakerVTable::new(|_| RawWaker::new(core::ptr::null(), &VTABLE), wake, wake, |_| {});
    fn wake(_: *const ()) {
        WAKES.fetch_add(1, Ordering::SeqCst);
    }
    // SAFETY: the vtable's functions touch nothing the pointer points to.
    unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) }
}

/// Spins until the waker has been woken more than `seen` times, or `within`
/// runs out; returns whether it was.
fn woken_after(seen: u32, within: Duration) -> bool {
    let start = Instant::now();
    while start.elapsed() < within {
        if WAKES.load(Ordering::SeqCst) > seen {
            return true;
        }
    }
    false
}

/// Polls `future` to its end, spinning between polls until it is woken.
fn block_on<F: Future>(future: F) -> F::Output {
    let waker = waker();
    let mut cx = Context::from_waker(&waker);
    let mut future = pin!(future);
    loop {
        let seen = WAKES.load(Ordering::SeqCst);
        if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return output;
        }
        assert!(woken_after(seen, Duration::from_millis(500)), "woken within 500 ms");
    }
}

fn check(passed: &mut u32, total: &mut u32, what: &str, good: bool) {
    *total += 1;
    if good {
        *passed += 1;
        println!("ok: {what}");
    } else {
        println!("FAILED: {what}");
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // SAFETY: nothing else in this program uses the pin, and its two halves,
    // RX reading and TX driving, have one user each, the controller.
    let (rx, tx) = unsafe { AnyPin::steal(SELFTEST_PIN).split() };
    let config = TwaiConfiguration::new_no_transceiver(peripherals.TWAI0, rx, tx, BaudRate::B500K, TwaiMode::SelfTest);
    let mut can = Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default().with_self_reception(true)).expect("the channel starts");
    println!("can-hal-esp-hal async wait, ESP32-S3 TWAI, self-test on GPIO{SELFTEST_PIN}");
    let (mut passed, mut total) = (0, 0);
    let waker = waker();
    let mut cx = Context::from_waker(&waker);
    let id = CanId::new_standard(0x123).expect("a standard id");

    {
        let seen = WAKES.load(Ordering::SeqCst);
        let mut wait = pin!(can.wait_event());
        let pending = wait.as_mut().poll(&mut cx).is_pending();
        let woken = woken_after(seen, Duration::from_millis(100));
        check(&mut passed, &mut total, "1. nothing queued: pending, not woken, dropped", pending && !woken);
    }

    let first = can.try_transmit(&CanFrame::new(id, &[0xA1]).expect("a frame")).expect("room");
    let (pending, woken, ready) = {
        let seen = WAKES.load(Ordering::SeqCst);
        let mut wait = pin!(can.wait_event());
        let pending = wait.as_mut().poll(&mut cx).is_pending();
        let woken = woken_after(seen, Duration::from_millis(50));
        (pending, woken, matches!(wait.as_mut().poll(&mut cx), Poll::Ready(Ok(()))))
    };
    let mut events = [None, None];
    for slot in &mut events {
        *slot = can.try_receive_event().expect("events");
    }
    println!("2. pending {pending}, woken {woken}, ready {ready}: {events:?}");
    let sent = events.iter().flatten().any(|event| matches!(event, Event::Transmitted { id, outcome: Outcome::Sent(_) } if *id == first));
    let heard = events.iter().flatten().any(|event| matches!(event, Event::Received(r) if r.frame().data() == [0xA1]));
    check(&mut passed, &mut total, "2. a frame, then a wait: pending, woken by the interrupt, ready, events left", pending && woken && ready && sent && heard);

    let second = can.try_transmit(&CanFrame::new(id, &[0xA2]).expect("a frame")).expect("room");
    let a = block_on(can.next_event()).expect("an event");
    let b = block_on(can.next_event()).expect("an event");
    println!("3. {a:?}, then {b:?}");
    let sent = |event: &Event<CanFrame, _>| matches!(event, Event::Transmitted { id, outcome: Outcome::Sent(_) } if *id == second);
    let heard = |event: &Event<CanFrame, _>| matches!(event, Event::Received(r) if r.frame().data() == [0xA2]);
    let both = (sent(&a) && heard(&b)) || (heard(&a) && sent(&b));
    check(&mut passed, &mut total, "3. next_event takes the report and the frame heard back, one at a time", both);

    if passed == total {
        println!("ok: done: {passed} of {total} passed");
    } else {
        println!("FAILED: done: {passed} of {total} passed");
    }
    loop {
        core::hint::spin_loop();
    }
}
