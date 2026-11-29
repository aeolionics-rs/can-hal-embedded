// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks `Recover::recover` on the ESP32's TWAI, with no bus: TX on G26 and
//! RX on G27, two pins not joined, RX pulled up. The controller reads every
//! bit it sends as recessive, so a frame's first dominant bit is a bit error,
//! and repeated it drives the controller bus-off; RX's steady recessive is
//! what recovery waits for, 128 runs of 11 bits (about 11 ms at 125 kbit/s).
//!
//! 1. Error active, `recover` does nothing.
//! 2. A frame handed over drives the controller bus-off, and is given up.
//! 3. `recover` starts recovery; how long until error active.
//! 4. Bus-off again; `recover`, then again 70% of the way through: the second
//!    does nothing, so the recovery takes as long as before, not longer.
//!
//! Each check is logged as it passes or fails.

#![no_std]
#![no_main]

use core::time::Duration;

use can_hal::{BusState, BusStatus, CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents, Recover};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_esp32::{EspClock, self_test_pin};
use esp_backtrace as _;
use esp_hal::time::Instant;
use esp_hal::twai::{BaudRate, TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

const TX: u8 = 26;
const RX: u8 = 27;

static STATE: State<EspClock, 32> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

fn check(passed: &mut u32, what: &str, good: bool) {
    if good {
        *passed += 1;
        println!("ok: {what}");
    } else {
        println!("FAILED: {what}");
    }
}

/// Waits up to a second for the bus state to become `state`; how long it took.
fn until_state(can: &mut Can<EspClock, 32>, state: BusState) -> Option<esp_hal::time::Duration> {
    let start = Instant::now();
    while start.elapsed() < esp_hal::time::Duration::from_secs(1) {
        while let Some(event) = can.try_receive_event().expect("events") {
            if let Event::BusStateChanged(now) = event
                && now == state
            {
                return Some(start.elapsed());
            }
        }
    }
    None
}

/// Hands over a frame and waits for the controller to go bus-off; whether it
/// did, and the frame was given up.
fn drive_bus_off(can: &mut Can<EspClock, 32>, frame: &CanFrame) -> bool {
    let Ok(id) = can.try_transmit(frame) else { return false };
    let (mut bus_off, mut given_up) = (false, false);
    let start = Instant::now();
    while !(bus_off && given_up) && start.elapsed() < esp_hal::time::Duration::from_secs(1) {
        match can.try_receive_event().expect("events") {
            Some(Event::BusStateChanged(BusState::BusOff)) => bus_off = true,
            Some(Event::Transmitted { id: done, outcome }) if done == id => given_up = matches!(outcome, Outcome::Failed(_)),
            _ => {}
        }
    }
    bus_off && given_up
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // SAFETY: nothing else uses the two pins.
    let (tx, rx) = unsafe { (self_test_pin(TX), self_test_pin(RX)) };
    let config = TwaiConfiguration::new_no_transceiver(peripherals.TWAI0, rx, tx, BaudRate::B125K, TwaiMode::Normal);
    let mut can = Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default()).expect("the channel starts");
    println!("can-hal-esp-hal busoff, ESP32 TWAI: 125 kbit/s, TX GPIO{TX}, RX GPIO{RX} (not joined)");
    let frame = CanFrame::new(CanId::new_standard(0x7E0).expect("a standard id"), &[1, 2, 3, 4]).expect("4 bytes");
    let mut passed = 0;

    can.recover().expect("recover");
    let counters = can.error_counters().expect("counters");
    check(&mut passed, "1. error active, recover does nothing", can.bus_state().expect("state") == BusState::ErrorActive && counters.transmit == 0);

    check(&mut passed, "2. a frame drives the controller bus-off, and is given up", drive_bus_off(&mut can, &frame));

    can.recover().expect("recover");
    let once = until_state(&mut can, BusState::ErrorActive);
    println!("   recovery took {once:?}");
    check(&mut passed, "3. recover starts recovery, which ends error active", once.is_some());

    let twice = if let Some(once) = once
        && drive_bus_off(&mut can, &frame)
    {
        can.recover().expect("recover");
        let start = Instant::now();
        let partway = esp_hal::time::Duration::from_micros(once.as_micros() * 7 / 10);
        while start.elapsed() < partway {
            core::hint::spin_loop();
        }
        can.recover().expect("recover");
        until_state(&mut can, BusState::ErrorActive).map(|rest| rest + partway)
    } else {
        None
    };
    println!("   with a second recover 70% of the way: {twice:?}");
    let not_restarted = matches!((once, twice), (Some(once), Some(twice)) if twice.as_micros() < once.as_micros() * 13 / 10);
    check(&mut passed, "4. a second recover during recovery doesn't restart it", not_restarted);

    println!("done: {passed} of 4 passed");
    let _ = Duration::ZERO;
    loop {
        core::hint::spin_loop();
    }
}
