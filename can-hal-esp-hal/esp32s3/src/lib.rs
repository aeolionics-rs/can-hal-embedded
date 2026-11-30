// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What the S3's programs share: the clock they give the channel, the bit
//! timing of a classic bus at 250 kbit/s, and the pin of the one-pin
//! self-test.

#![no_std]

use core::time::Duration;

use can_hal_esp_hal::Clock;
use esp_hal::time::Instant;
use esp_hal::twai::{BaudRate, TimingConfig};

/// esp-hal's monotonic clock, for the channel's timestamps and timeouts.
pub struct EspClock;

impl Clock for EspClock {
    type Instant = Instant;

    fn now() -> Instant {
        Instant::now()
    }

    fn deadline(timeout: Duration) -> Instant {
        Instant::now() + esp_hal::time::Duration::from_micros(u64::try_from(timeout.as_micros()).unwrap_or(u64::MAX))
    }

    fn has_passed(deadline: &Instant) -> bool {
        Instant::now() >= *deadline
    }
}

/// 250 kbit/s from the 80 MHz APB clock: 20 to the quantum, 16 quanta to the
/// bit, sampled after 14 of them (87.5%). esp-hal's own `B250K` samples at
/// 80%.
pub const BAUD_250K: BaudRate = BaudRate::Custom(TimingConfig {
    baud_rate_prescaler: 20,
    sync_jump_width: 2,
    tseg_1: 13,
    tseg_2: 2,
    triple_sample: false,
});

/// The pin the one-pin self-test programs (`selftest`, `wait`) take for TX
/// and RX both, open drain with its pull-up: `ESP_TWAI_SELFTEST_PIN` at build
/// time, or GPIO4. It must have nothing on it that loads the line: on an
/// `AtomS3` Lite GPIO4 carries no frame (the controller never starts one,
/// most likely as the board's IR LED driver on that pin holds the line low),
/// so build with `ESP_TWAI_SELFTEST_PIN=7` there.
pub const SELFTEST_PIN: u8 = pin(option_env!("ESP_TWAI_SELFTEST_PIN"), 4);

/// A pin number given at build time, or `default`.
const fn pin(given: Option<&str>, default: u8) -> u8 {
    match given {
        Some(given) => match u8::from_str_radix(given, 10) {
            Ok(pin) => pin,
            Err(_) => panic!("ESP_TWAI_SELFTEST_PIN is a GPIO number"),
        },
        None => default,
    }
}
