// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What the ESP32's programs share: the clock they give the channel, the bit
//! timing of a classic bus at 250 kbit/s, the pins of the transceiver and of
//! a self-test.

#![no_std]

use core::time::Duration;

use can_hal_esp_hal::Clock;
use esp_hal::gpio::AnyPin;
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

/// A number given at build time, or `default`.
const fn pin(var: Option<&str>, default: u8) -> u8 {
    let Some(var) = var else { return default };
    let bytes = var.as_bytes();
    let mut value: u8 = 0;
    let mut i = 0;
    while i < bytes.len() {
        value = value * 10 + (bytes[i] - b'0');
        i += 1;
    }
    value
}

/// The transceiver's TX and RX pins: G32 and G33, as on an `M5Stack` `Core2`'s
/// Grove port A, unless `ESP_TWAI_TX` and `ESP_TWAI_RX` say otherwise at build
/// time. A board whose transceiver needs its supply turned on (the `Core2`'s
/// PMU powers that port) is set up before these programs run: they don't.
pub const BUS_TX: u8 = pin(option_env!("ESP_TWAI_TX"), 32);
pub const BUS_RX: u8 = pin(option_env!("ESP_TWAI_RX"), 33);

/// A pin for a self-test, TX and RX on one, open drain with its pull-up:
/// G26, on the `Core2`'s M-Bus and free with nothing on it, unless
/// `ESP_TWAI_SELF_TEST` says otherwise at build time.
pub const SELF_TEST_PIN: u8 = pin(option_env!("ESP_TWAI_SELF_TEST"), 26);

/// The transceiver's pins, RX then TX, for a controller's configuration.
///
/// # Safety
///
/// Nothing else may use [`BUS_RX`] or [`BUS_TX`]: they are taken by number,
/// not from `Peripherals`.
#[must_use]
pub unsafe fn bus_pins() -> (AnyPin<'static>, AnyPin<'static>) {
    // SAFETY: as the caller promises.
    unsafe { (AnyPin::steal(BUS_RX), AnyPin::steal(BUS_TX)) }
}

/// A self-test pin, for a controller's configuration without a transceiver.
///
/// # Safety
///
/// Nothing else may use the pin.
#[must_use]
pub unsafe fn self_test_pin(pin: u8) -> AnyPin<'static> {
    // SAFETY: as the caller promises.
    unsafe { AnyPin::steal(pin) }
}
