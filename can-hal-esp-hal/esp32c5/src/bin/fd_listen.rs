// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Listens to an FD bus at 500 kbit/s and 2 Mbit/s through a transceiver
//! rated for it, never driving it (listen-only: no frames, no
//! acknowledgements, no error frames, TX held recessive), alternately as a
//! channel of classic frames and as one of `Frame`s. TX is GPIO25 and RX
//! GPIO26, as in `listen`.
//!
//! A channel of classic frames (`State<_, _, CanFrame>`) must deliver every
//! classic frame and count each FD frame received and dropped, never queuing
//! it. The channel of `Frame`s is the control: on the same bus it must deliver
//! both kinds, dropping nothing, which shows the transceiver and the timing
//! carry the FD frames the first one drops.
//!
//! Frames come in bursts from another node. A burst ends after a second with
//! nothing received; the program then prints what the channel delivered and
//! what its statistics counted, and binds the controller to the other kind of
//! channel for the next burst, starting with classic frames. Send the same
//! burst twice, a few seconds apart, to see both.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{BusStatistics, BusStatus, CanFrame, Event, Frame, ReceiveEvents, Statistics};
use can_hal_esp_hal::canfd::{Can, ChannelFrame, Driver, Options, State};
use can_hal_esp_hal_c5::{CLOCK_HZ, DATA_2M as DATA, EspClock, NOMINAL_500K as NOMINAL};
use esp_backtrace as _;
use esp_hal::canfd::{CanFd, Config, FD_TIMING_LIMITS, Mode, NOMINAL_TIMING_LIMITS, Timing};
use esp_hal::time::Instant;
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

/// Room for a burst of every classic and FD frame kind, and some.
const EVENTS: usize = 128;

/// Quiet that ends a burst.
const QUIET: Duration = Duration::from_secs(1);

static CLASSIC: State<EspClock, EVENTS, CanFrame> = State::new();
static FRAMES: State<EspClock, EVENTS, Frame> = State::new();

/// Each state does nothing until a channel binds it, so both can be handed
/// the interrupt.
#[esp_hal::handler]
fn on_can() {
    CLASSIC.on_interrupt();
    FRAMES.on_interrupt();
}

/// What a channel delivered in a burst, and what its statistics counted.
#[derive(Default)]
struct Burst {
    classic: u64,
    fd: u64,
    received: u64,
    dropped: u64,
    overruns: u64,
    bus_errors: u64,
}

/// Prints a timing as bit rate and sample point.
fn describe(name: &str, timing: &Timing) {
    println!("  {name}: {} bit/s, sample point {}.{}%", timing.bit_rate(CLOCK_HZ), timing.sample_point_permille() / 10, timing.sample_point_permille() % 10);
}

fn counts(statistics: &BusStatistics) -> (u64, u64, u64, u64) {
    (statistics.rx_frames.unwrap_or(0), statistics.rx_dropped.unwrap_or(0), statistics.rx_overruns.unwrap_or(0), statistics.bus_errors.unwrap_or(0))
}

/// Binds `driver` to `state` as a channel of `F`s, reads one burst, and gives
/// the driver back.
fn burst<F: ChannelFrame + core::fmt::Debug>(name: &str, driver: Driver, state: &'static State<EspClock, EVENTS, F>) -> Driver {
    let mut can = Can::new(driver, state, on_can, Options::default()).expect("the channel starts");
    println!("{name}: waiting for a burst");
    let (received, dropped, overruns, bus_errors) = counts(&can.statistics().expect("statistics"));
    let mut burst = Burst::default();
    let mut last_change: Option<Instant> = None;
    let mut seen = received;
    loop {
        match can.receive_event_timeout(Duration::from_millis(10)).expect("events") {
            Some(Event::Received(received)) => {
                let frame: Frame = received.into_frame().into();
                match frame {
                    Frame::Can(_) => burst.classic += 1,
                    Frame::Fd(_) => burst.fd += 1,
                }
            }
            Some(Event::BusStateChanged(state)) => println!("  bus state: {state:?}"),
            Some(other) => println!("  {other:?}"),
            None => {}
        }
        let now = counts(&can.statistics().expect("statistics"));
        if now.0 != seen {
            seen = now.0;
            last_change = Some(Instant::now());
        }
        if let Some(changed) = last_change
            && changed.elapsed().as_micros() >= u64::try_from(QUIET.as_micros()).unwrap_or(u64::MAX)
        {
            burst.received = now.0 - received;
            burst.dropped = now.1 - dropped;
            burst.overruns = now.2 - overruns;
            burst.bus_errors = now.3 - bus_errors;
            break;
        }
    }
    let delivered = burst.classic + burst.fd;
    println!(
        "{name}: delivered {} classic and {} FD; counted {} received, {} dropped, {} overruns, {} bus errors; {:?}, {:?}",
        burst.classic,
        burst.fd,
        burst.received,
        burst.dropped,
        burst.overruns,
        burst.bus_errors,
        can.bus_state().expect("bus state"),
        can.error_counters().expect("counters")
    );
    let consistent = delivered + burst.dropped == burst.received && burst.overruns == 0 && burst.bus_errors == 0;
    println!("{name}: {}", if consistent { "consistent: every frame received was delivered or dropped" } else { "INCONSISTENT" });
    can.release()
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    assert!(NOMINAL.is_valid(&NOMINAL_TIMING_LIMITS), "the nominal timing fits the controller");
    assert!(DATA.is_valid(&FD_TIMING_LIMITS), "the data timing fits the controller");
    let config = Config::default().with_mode(Mode::ListenOnly).with_nominal_timing(NOMINAL).with_fd_timing(DATA);
    let mut driver = CanFd::new(peripherals.TWAI0, config).expect("the configuration fits").with_rx(peripherals.GPIO26).with_tx(peripherals.GPIO25);
    println!("can-hal-esp-hal FD listen-only, ESP32-C5: TX GPIO25 (held recessive), RX GPIO26");
    describe("nominal", &NOMINAL);
    describe("data", &DATA);
    loop {
        driver = burst("classic channel", driver, &CLASSIC);
        driver = burst("Frame channel", driver, &FRAMES);
    }
}
