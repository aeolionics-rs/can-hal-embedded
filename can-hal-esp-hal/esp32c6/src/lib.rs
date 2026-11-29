// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What the C6's programs share: the clock they give the channel, the bit
//! timing of a classic bus at 250 kbit/s, the pins of the transceiver and of
//! a self-test, and which controller is on the bus.

#![no_std]

use core::time::Duration;

use can_hal_esp_hal::Clock;
use can_hal_esp_hal::twai::Controller;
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

/// 250 kbit/s, as the S3's: 20 to the quantum from 80 MHz (esp-hal halves
/// the prescaler on the C6, whose TWAI runs from 40 MHz), 16 quanta to the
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

/// The transceiver's TX and RX pins: on the `NanoC6`'s Grove port,
/// GPIO2 (white) and GPIO1 (yellow) unless `ESP_TWAI_TX` and `ESP_TWAI_RX`
/// say otherwise at build time.
pub const BUS_TX: u8 = pin(option_env!("ESP_TWAI_TX"), 2);
pub const BUS_RX: u8 = pin(option_env!("ESP_TWAI_RX"), 1);

/// Pins free on the `NanoC6` for a controller's self-test, TX and RX on one,
/// open drain with its pull-up: one for each controller.
pub const SELF_TEST_PINS: [u8; 2] = [5, 6];

/// The controller on the bus: the first unless `ESP_TWAI_CONTROLLER=1` at
/// build time. The other self-tests where a program uses both.
pub const ON_BUS: Controller = match pin(option_env!("ESP_TWAI_CONTROLLER"), 0) {
    1 => Controller::Twai1,
    _ => Controller::Twai0,
};

/// The other controller.
#[must_use]
pub const fn other(controller: Controller) -> Controller {
    match controller {
        Controller::Twai1 => Controller::Twai0,
        _ => Controller::Twai1,
    }
}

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
