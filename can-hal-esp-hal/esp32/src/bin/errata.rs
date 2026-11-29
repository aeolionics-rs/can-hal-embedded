// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the ESP32 TWAI's receive errata (ESP-IDF's `TWAI_LL_HAS_RX_FRAME_ISSUE`
//! and `TWAI_LL_HAS_RX_FIFO_ISSUE`) on a bus another device floods with frames
//! of one identifier and one payload (`cangen can0 -g 0 -i -e -I 1CFFF0FD -L 8
//! -D 0123456789ABCDEF`), listening only, through the transceiver on an
//! `M5Stack` `Core2`'s Grove port A ([`BUS_TX`], [`BUS_RX`]).
//!
//! - Every frame of that identifier should carry that payload: one that
//!   doesn't is corrupt, as a bus error in a frame's data or CRC field can
//!   spoil the next frame's data.
//! - From 30 s on, every 2 s it holds interrupts off for 60 ms, so the receive
//!   FIFO overruns past its 64-frame count, which can leave it unrecoverable:
//!   frames should keep coming after each.
//!
//! Every 5 s it says how many frames came, how many were corrupt, and the
//! channel's statistics; after 60 s, a summary.

#![no_std]
#![no_main]

use can_hal::{CanId, Event, ReceiveEvents, Statistics};
use can_hal_esp_hal::twai::{Can, Controller, Options, State};
use can_hal_esp_hal_esp32::{BAUD_250K, BUS_RX, BUS_TX, EspClock, bus_pins};
use esp_backtrace as _;
use esp_hal::time::{Duration, Instant};
use esp_hal::twai::{TwaiConfiguration, TwaiMode};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

const FLOOD_ID: u32 = 0x1CFF_F0FD;
const PAYLOAD: [u8; 8] = [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF];

static STATE: State<EspClock, 64> = State::new();

#[esp_hal::handler]
fn on_twai() {
    STATE.on_interrupt();
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    can_hal_esp_hal_esp32::grove_power(peripherals.I2C0, peripherals.GPIO21, peripherals.GPIO22).expect("the Core2's PMU answers");
    // SAFETY: nothing else uses the transceiver's pins.
    let (rx, tx) = unsafe { bus_pins() };
    let config = TwaiConfiguration::new(peripherals.TWAI0, rx, tx, BAUD_250K, TwaiMode::ListenOnly);
    let mut can = Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default()).expect("the channel starts");
    println!("can-hal-esp-hal errata, ESP32 TWAI: listen-only, 250 kbit/s, TX GPIO{BUS_TX}, RX GPIO{BUS_RX}");

    let flood = CanId::new_extended(FLOOD_ID).expect("a 29-bit identifier");
    let start = Instant::now();
    let mut report = start + Duration::from_secs(5);
    let mut next_hold = start + Duration::from_secs(30);
    let (mut frames, mut corrupt, mut holds, mut after_last_hold) = (0u32, 0u32, 0u32, 0u32);
    loop {
        while let Some(event) = can.try_receive_event().expect("events") {
            if let Event::Received(received) = event
                && received.frame().id() == flood
            {
                frames += 1;
                after_last_hold += 1;
                if received.frame().data() != PAYLOAD {
                    corrupt += 1;
                    if corrupt <= 5 {
                        println!("corrupt: {:02X?}", received.frame().data());
                    }
                }
            }
        }
        let now = Instant::now();
        if now >= next_hold && now < start + Duration::from_secs(60) {
            next_hold += Duration::from_secs(2);
            holds += 1;
            after_last_hold = 0;
            // Interrupts off: the receive FIFO fills and overruns.
            critical_section::with(|_| {
                let until = Instant::now() + Duration::from_millis(60);
                while Instant::now() < until {
                    core::hint::spin_loop();
                }
            });
        }
        if now >= report {
            report += Duration::from_secs(5);
            println!(
                "{}s: {frames} frames, {corrupt} corrupt, {holds} holds, {after_last_hold} since the last; {:?}",
                (now - start).as_secs(),
                can.statistics().expect("statistics")
            );
            if now >= start + Duration::from_secs(60) {
                let ok = corrupt == 0 && (holds == 0 || after_last_hold > 0);
                println!("{} done: {frames} frames, {corrupt} corrupt, {holds} holds, {after_last_hold} frames since the last hold", if ok { "ok:" } else { "FAILED:" });
                loop {
                    core::hint::spin_loop();
                }
            }
        }
    }
}
