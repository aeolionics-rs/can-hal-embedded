// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What the ESP32's programs share: the clock they give the channel, the bit
//! timing of a classic bus at 250 kbit/s, the pins of the transceiver and of
//! a self-test, and the `M5Stack` `Core2`'s power for its Grove port.

#![no_std]

use core::time::Duration;

use can_hal_esp_hal::Clock;
use esp_hal::gpio::AnyPin;
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::peripherals::{GPIO21, GPIO22, I2C0};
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

/// The transceiver's TX and RX pins: on an `M5Stack` `Core2`'s Grove port A
/// (red), G32 (white) and G33 (yellow), unless `ESP_TWAI_TX` and
/// `ESP_TWAI_RX` say otherwise at build time.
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

/// The `Core2`'s power management IC, an AXP192, on its internal I2C bus
/// (SDA G21, SCL G22).
const AXP192: u8 = 0x34;

/// Turns on the 5 V the `Core2` gives its Grove port A, as `M5Stack`'s
/// `M5Unified` does for the original `Core2` (with an AXP192; the v1.1 has an
/// AXP2101 instead): GPIO0's LDO at 2.8 V, GPIO0 as that LDO's output, and
/// EXTEN on. A program before this one may have left them off, or the PMU
/// may be fresh from a power cycle.
///
/// # Errors
///
/// The I2C bus's, if the PMU doesn't answer.
///
/// # Panics
///
/// Never: the I2C configuration is esp-hal's default.
pub fn grove_power(i2c: I2C0<'static>, sda: GPIO21<'static>, scl: GPIO22<'static>) -> Result<(), esp_hal::i2c::master::Error> {
    let mut i2c = I2c::new(i2c, I2cConfig::default()).expect("the I2C configuration").with_sda(sda).with_scl(scl);
    // reg91h: GPIO0 LDO voltage, 2.8 V; reg90h: GPIO0 as the LDO's output.
    i2c.write(AXP192, &[0x91, 0xA0])?;
    i2c.write(AXP192, &[0x90, 0x02])?;
    // reg12h: the power outputs; bit 6 EXTEN, the others as they are.
    let mut outputs = [0u8];
    i2c.write_read(AXP192, &[0x12], &mut outputs)?;
    i2c.write(AXP192, &[0x12, outputs[0] | 1 << 6])?;
    Ok(())
}
