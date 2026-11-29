// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the ESP32 TWAI's bus-off recovery erratum (ESP-IDF's
//! `TWAI_LL_HAS_BUSOFF_REC_ISSUE`): if receive errors come as the controller
//! goes bus-off, its receive error counter can be non-zero once bus-off, and as
//! recovery needs both counters at 0, it stalls.
//!
//! No bus: TX on G26, not joined to anything, and RX on G27, which this
//! program drives itself (the pad's input to the controller, its output from
//! here). While a frame retransmits, it puts bursts of noise on RX with idle
//! gaps between, so the controller counts errors as receiver (in the bursts)
//! and as transmitter (its frame, started in a gap, reads back wrong), and
//! goes bus-off. Once the controller is bus-off it keeps the noise up for
//! a while (none, 1 ms, 5 ms), then holds RX recessive, reads the error
//! counters, calls `recover`, and waits up to a second for error active.
//!
//! One line per trial, then a summary.

#![no_std]
#![no_main]

use can_hal::{BusState, BusStatus, CanFrame, CanId, ConfirmedTransmit, Event, ReceiveEvents, Recover};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_esp32::{EspClock, self_test_pin};
use esp_backtrace as _;
use esp_hal::gpio::{Flex, InputConfig, OutputConfig, Pull};
use esp_hal::time::{Duration, Instant};
use esp_hal::twai::{BaudRate, TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

const TX: u8 = 26;
const RX: u8 = 27;
/// Trials for each time the noise goes on after bus-off.
const TRIALS: u32 = 20;
const NOISE_AFTER_MS: [u64; 3] = [0, 1, 5];

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

/// A small pseudo-random sequence for the noise's intervals.
struct Lfsr(u32);

impl Lfsr {
    fn next(&mut self) -> u32 {
        let bit = (self.0 ^ (self.0 >> 2) ^ (self.0 >> 3) ^ (self.0 >> 5)) & 1;
        self.0 = (self.0 >> 1) | (bit << 15);
        self.0
    }
}

/// Puts noise on `rx` until `until`, or until `stop` says so: bursts of 50 to
/// 300 µs toggled at intervals of 3 to 34 µs, each followed by 100 to 200 µs
/// of recessive, longer than 11 bits, so that the controller sees the bus idle
/// and starts its own frame, into a bit error.
fn noise(rx: &mut Flex<'_>, lfsr: &mut Lfsr, until: Instant, mut stop: impl FnMut() -> bool) -> bool {
    let spin = |until: Instant| {
        while Instant::now() < until {
            core::hint::spin_loop();
        }
    };
    while Instant::now() < until {
        let burst = Instant::now() + Duration::from_micros(u64::from(50 + lfsr.next() % 251));
        while Instant::now() < burst {
            rx.toggle();
            spin(Instant::now() + Duration::from_micros(u64::from(3 + lfsr.next() % 32)));
        }
        rx.set_high();
        spin(Instant::now() + Duration::from_micros(u64::from(100 + lfsr.next() % 101)));
        if stop() {
            return true;
        }
    }
    false
}

/// Whether an event since the last look says the controller went bus-off.
fn went_bus_off(can: &mut Can<EspClock, 32>) -> bool {
    let mut off = false;
    while let Some(event) = can.try_receive_event().expect("events") {
        if let Event::BusStateChanged(BusState::BusOff) = event {
            off = true;
        }
    }
    off
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let mut rx = Flex::new(peripherals.GPIO27);
    rx.apply_input_config(&InputConfig::default().with_pull(Pull::Up));
    rx.apply_output_config(&OutputConfig::default());
    rx.set_input_enable(true);
    rx.set_high();
    rx.set_output_enable(true);
    // SAFETY: nothing else uses the TX pin.
    let tx = unsafe { self_test_pin(TX) };
    let config = TwaiConfiguration::new_no_transceiver(peripherals.TWAI0, rx.peripheral_input(), tx, BaudRate::B125K, TwaiMode::Normal);
    let mut can = Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default()).expect("the channel starts");
    println!("can-hal-esp-hal busoff_rec, ESP32 TWAI: 125 kbit/s, TX GPIO{TX} (not joined), RX GPIO{RX} driven with noise");
    let frame = CanFrame::new(CanId::new_standard(0x7E1).expect("a standard id"), &[0x55; 8]).expect("8 bytes");
    let mut lfsr = Lfsr(0xACE1);
    let (mut stalled, mut recovered, mut rec_nonzero) = (0u32, 0u32, 0u32);
    'trials: for after in NOISE_AFTER_MS {
        for trial in 0..TRIALS {
            rx.set_high();
            // Error active, nothing left over.
            let _ = went_bus_off(&mut can);
            if can.try_transmit(&frame).is_err() {
                println!("after {after} ms, trial {trial}: no room for the frame");
                break 'trials;
            }
            let bus_off = noise(&mut rx, &mut lfsr, Instant::now() + Duration::from_secs(2), || went_bus_off(&mut can));
            if !bus_off {
                println!("after {after} ms, trial {trial}: no bus-off in 2 s, {:?}", can.error_counters());
                break 'trials;
            }
            noise(&mut rx, &mut lfsr, Instant::now() + Duration::from_millis(after), || false);
            rx.set_high();
            let counters = can.error_counters().expect("counters");
            if counters.receive != 0 {
                rec_nonzero += 1;
            }
            can.recover().expect("recover");
            let start = Instant::now();
            let mut back = None;
            while start.elapsed() < Duration::from_secs(1) {
                while let Some(event) = can.try_receive_event().expect("events") {
                    if let Event::BusStateChanged(BusState::ErrorActive) = event {
                        back = Some(start.elapsed());
                    }
                }
                if back.is_some() {
                    break;
                }
            }
            if let Some(took) = back {
                recovered += 1;
                println!("after {after} ms, trial {trial}: at bus-off TEC {} REC {}; recovered in {} µs", counters.transmit, counters.receive, took.as_micros());
            } else {
                stalled += 1;
                println!(
                    "after {after} ms, trial {trial}: at bus-off TEC {} REC {}; STALLED, still {:?} {:?} after 1 s",
                    counters.transmit,
                    counters.receive,
                    can.bus_state(),
                    can.error_counters()
                );
                break 'trials;
            }
        }
    }
    println!("{} done: {recovered} recovered, {stalled} stalled, {rec_nonzero} with REC non-zero at bus-off", if stalled == 0 { "ok:" } else { "FAILED:" });
    loop {
        core::hint::spin_loop();
    }
}
