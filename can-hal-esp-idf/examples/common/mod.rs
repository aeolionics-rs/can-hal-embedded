// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The controller for an example, on the pins chosen at build time.

use can_hal_esp_idf::{Config, Twai};
use esp_idf_svc::hal::gpio::{AnyInputPin, AnyOutputPin};

/// The controller, stopped, at 250 kbit/s in normal mode, with CAN TX and RX on GPIO 5 and 6 as on M5Stack's Atomic CAN Base, or on
/// `ESP_TWAI_TX` and `ESP_TWAI_RX`, which may be the same pin, with no transceiver.
#[allow(dead_code, reason = "each example uses one of these")]
pub fn twai() -> Twai {
    twai_with(Config::new(250_000))
}

/// [`twai`] with `config`.
#[allow(dead_code, reason = "each example uses one of these")]
pub fn twai_with(config: Config) -> Twai {
    let pin = |var: Option<&str>, default| var.and_then(|v| v.parse().ok()).unwrap_or(default);
    let (tx, rx) = (pin(option_env!("ESP_TWAI_TX"), 5), pin(option_env!("ESP_TWAI_RX"), 6));
    // SAFETY: an example uses these pins for nothing else, and a number chosen at build time can't be
    // one of `Peripherals`' fields. The chip takes one pin for both, for a controller to hear itself.
    let (tx, rx) = unsafe { (AnyOutputPin::steal(tx), AnyInputPin::steal(rx)) };
    Twai::new(tx, rx, config)
}
