// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The TWAI channel's async wait ([`AsyncReceiveEvents`]) on an ESP32, with no
//! bus and no transceiver: TX and RX on one pin ([`SELF_TEST_PIN`]), self-test
//! mode with self reception, as in `selftest`. A waker of its own counts how
//! often the interrupt handler wakes the waiting task, so no executor is
//! needed. Prints each check as it passes or fails:
//!
//! 1. Nothing queued: the wait is pending, and nothing wakes it in 100 ms; it
//!    is dropped.
//! 2. A frame handed over, then a wait: pending at first, woken by the
//!    interrupt once the frame is done, then ready, leaving its report and the
//!    frame heard back to take.
//! 3. `next_event` takes a second frame's events, its report and the frame
//!    heard back, one at a time (a node hearing its own frame may report it in
//!    either order).
//! 4. The ESP32's lost transmit interrupt (ESP-IDF's
//!    `TWAI_LL_HAS_INTR_LOST_ISSUE`), which the wait looks for each time it is
//!    polled: [`RUN`] frames, each handed over once the one before has been
//!    reported and heard back, every event taken through `wait_event` and
//!    `try_receive_event`. A wait not woken within [`TIMEOUT`] is polled once
//!    more, as a timer would, and a report that comes only then is counted as
//!    caught by the poll; one that doesn't come even then, as lost. Prints how
//!    long the reports took, and how many took longer than [`LATE`], a
//!    frame's time beyond the frame's own. With self reception, the frame
//!    heard back raises a receive interrupt as the transmission ends, and the
//!    handler then takes a frame outstanding with the buffer free as sent,
//!    lost interrupt or not.
//! 5. The same run on a channel without self reception: the frame is sent
//!    (self-test mode needs no acknowledgement) but not heard back, so only
//!    the transmit interrupt can wake the wait, and a lost one is left to the
//!    wait's poll.

#![no_std]
#![no_main]

use core::future::Future;
use core::pin::pin;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};

use can_hal::{AsyncReceiveEvents, CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_esp32::{EspClock, SELF_TEST_PIN, self_test_pin};
use esp_backtrace as _;
use esp_hal::peripherals::TWAI0;
use esp_hal::time::{Duration, Instant};
use esp_hal::twai::{BaudRate, TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

static STATE: State<EspClock, 16> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

/// How many frames the fourth and fifth checks send.
const RUN: u32 = 100_000;
/// How long those checks wait for a wake before polling once more.
const TIMEOUT: Duration = Duration::from_millis(100);
/// The longest a frame of those checks' (a standard identifier, four
/// bytes) takes at 500 kbit/s: 66 bits that can be stuffed, with at most 16
/// stuff bits, then 10 more and the 3 of the interframe space, 95 bits of
/// 2 µs.
const FRAME: Duration = Duration::from_micros(190);
/// A report later than this after its hand-over took a frame's time longer
/// than its frame.
const LATE: Duration = Duration::from_micros(2 * 190);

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

/// Spins until the waker has been woken more than `seen` times, or `until`
/// passes; returns whether it was.
fn woken_by(seen: u32, until: Instant) -> bool {
    while Instant::now() < until {
        if WAKES.load(Ordering::SeqCst) > seen {
            return true;
        }
    }
    WAKES.load(Ordering::SeqCst) > seen
}

/// Spins until the waker has been woken more than `seen` times, or `within`
/// runs out; returns whether it was.
fn woken_after(seen: u32, within: Duration) -> bool {
    woken_by(seen, Instant::now() + within)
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

/// How a wait of those checks ended.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Waited {
    /// Ready, at once or once woken.
    Ready,
    /// Not woken by the deadline, but ready when polled once more.
    ByPoll,
    /// Not woken by the deadline, and pending when polled once more.
    TimedOut,
}

/// Waits for an event until `deadline`, polling once more then if not woken.
fn wait_until(can: &mut Can<EspClock, 16>, cx: &mut Context<'_>, deadline: Instant) -> Waited {
    let mut wait = pin!(can.wait_event());
    loop {
        let seen = WAKES.load(Ordering::SeqCst);
        if wait.as_mut().poll(cx).is_ready() {
            return Waited::Ready;
        }
        if !woken_by(seen, deadline) {
            return if wait.as_mut().poll(cx).is_ready() { Waited::ByPoll } else { Waited::TimedOut };
        }
    }
}

/// What those checks counted.
struct Run {
    /// The check's number.
    check: u8,
    /// Whether the frames are heard back.
    hear: bool,
    /// Frames handed over.
    sent: u32,
    /// Reports that came only when a wait not woken was polled once more.
    by_poll: u32,
    /// Reports that never came.
    lost: u32,
    /// Frames not heard back.
    unheard: u32,
    /// Events neither the frame's report nor the frame heard back.
    strays: u32,
    /// Reports later than [`LATE`].
    late: u32,
    /// Reports by how long they took: under 250 µs, 500 µs, 1 ms, 10 ms,
    /// 100 ms, and later.
    buckets: [u32; 6],
    /// The quickest and slowest reports, and the sum of all, in µs; the
    /// quickest starts at `u64::MAX`.
    min: u64,
    max: u64,
    total: u64,
}

impl Run {
    fn new(check: u8, hear: bool) -> Self {
        Self {
            check,
            hear,
            sent: 0,
            by_poll: 0,
            lost: 0,
            unheard: 0,
            strays: 0,
            late: 0,
            buckets: [0; 6],
            min: u64::MAX,
            max: 0,
            total: 0,
        }
    }

    fn took(&mut self, micros: u64) {
        let bucket = match micros {
            0..250 => 0,
            250..500 => 1,
            500..1_000 => 2,
            1_000..10_000 => 3,
            10_000..100_000 => 4,
            _ => 5,
        };
        self.buckets[bucket] += 1;
        if micros > LATE.as_micros() {
            self.late += 1;
        }
        self.min = self.min.min(micros);
        self.max = self.max.max(micros);
        self.total += micros;
    }

    fn print(&self) {
        let reported = u64::from(self.sent - self.lost).max(1);
        println!(
            "{}. {} sent: {} lost, {} caught by a poll, {} not heard back, {} strays; {} later than {} µs; took {}..{} µs, mean {} µs; under 250 µs/500 µs/1 ms/10 ms/100 ms/later: {:?}",
            self.check,
            self.sent,
            self.lost,
            self.by_poll,
            self.unheard,
            self.strays,
            self.late,
            LATE.as_micros(),
            self.min,
            self.max,
            self.total / reported,
            self.buckets
        );
    }
}

/// Hands over one frame of a run, then waits for its report and, if the run
/// hears its frames back, the frame heard back, `TIMEOUT` for each wait.
/// Returns whether the run can go on.
fn one(can: &mut Can<EspClock, 16>, cx: &mut Context<'_>, run: &mut Run, n: u32) -> bool {
    let id = CanId::new_standard(0x123).expect("a standard id");
    let data = n.to_le_bytes();
    let frame = CanFrame::new(id, &data).expect("a frame");
    let start = Instant::now();
    let Ok(transmit) = can.try_transmit(&frame) else {
        println!("FAILED: {}. frame {n} not handed over", run.check);
        return false;
    };
    run.sent += 1;
    let (mut reported, mut heard) = (false, !run.hear);
    while !(reported && heard) {
        let by_poll = match wait_until(can, cx, Instant::now() + TIMEOUT) {
            Waited::Ready => false,
            Waited::ByPoll => true,
            Waited::TimedOut => break,
        };
        while let Some(event) = can.try_receive_event().expect("events") {
            match event {
                Event::Transmitted { id, outcome: Outcome::Sent(_) } if id == transmit && !reported => {
                    reported = true;
                    run.took(start.elapsed().as_micros());
                    if by_poll {
                        run.by_poll += 1;
                    }
                }
                Event::Received(r) if r.frame().data() == data && !heard => heard = true,
                other => {
                    run.strays += 1;
                    if run.strays <= 10 {
                        println!("{}. frame {n}: stray {other:?}", run.check);
                    }
                }
            }
        }
    }
    if !heard {
        run.unheard += 1;
    }
    if !reported {
        run.lost += 1;
        println!("{}. frame {n}: no report in {} ms", run.check, TIMEOUT.as_millis());
        // The buffer stays taken until the frame is reported: give it a second
        // more, then stop.
        while let Some(event) = can.receive_event_timeout(core::time::Duration::from_secs(1)).expect("events") {
            println!("{}. frame {n}, late: {event:?}", run.check);
            if matches!(event, Event::Transmitted { id, .. } if id == transmit) {
                return true;
            }
        }
        return false;
    }
    true
}

/// A run of [`RUN`] frames; returns whether every frame was reported, and
/// heard back if `hear`, with nothing else.
fn long_run(can: &mut Can<EspClock, 16>, cx: &mut Context<'_>, check: u8, hear: bool) -> bool {
    println!(
        "{check}. {RUN} frames{}, {} µs each at most, a wait polled once more after {} ms without a wake",
        if hear { ", heard back" } else { ", not heard back" },
        FRAME.as_micros(),
        TIMEOUT.as_millis()
    );
    let mut run = Run::new(check, hear);
    for n in 0..RUN {
        if !one(can, cx, &mut run, n) {
            break;
        }
        if n % 10_000 == 9_999 && n + 1 < RUN {
            run.print();
        }
    }
    run.print();
    run.sent == RUN && run.lost == 0 && run.unheard == 0 && run.strays == 0
}

/// A channel on TWAI0 in self-test mode on the self-test pin, with self
/// reception or not.
fn channel(self_reception: bool) -> Can<EspClock, 16> {
    // SAFETY: the previous channel on TWAI0, and its pin, were released, or
    // there was none; nothing else uses them. The pin's two halves, RX
    // reading and TX driving, have one user each, the controller.
    let (twai, (rx, tx)) = unsafe { (TWAI0::steal(), self_test_pin(SELF_TEST_PIN).split()) };
    let config = TwaiConfiguration::new_no_transceiver(twai, rx, tx, BaudRate::B500K, TwaiMode::SelfTest);
    Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default().with_self_reception(self_reception)).expect("the channel starts")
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
    let _peripherals = esp_hal::init(esp_hal::Config::default());
    let mut can = channel(true);
    println!("can-hal-esp-hal async wait, ESP32 TWAI, self-test on GPIO{SELF_TEST_PIN}");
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

    let good = long_run(&mut can, &mut cx, 4, true);
    check(&mut passed, &mut total, "4. every report came through the wait, none lost, every frame heard back", good);

    let _ = can.release();
    let mut can = channel(false);
    let good = long_run(&mut can, &mut cx, 5, false);
    check(&mut passed, &mut total, "5. without self reception: every report came through the wait, none lost", good);

    if passed == total {
        println!("ok: done: {passed} of {total} passed");
    } else {
        println!("FAILED: done: {passed} of {total} passed");
    }
    loop {
        core::hint::spin_loop();
    }
}
