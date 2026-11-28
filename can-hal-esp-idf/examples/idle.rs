// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Leaves a board on the bus doing nothing, so that a reset doesn't run a test there: the transceiver's
//! TXD held high, recessive. It neither sends nor acknowledges. Keep that wire connected: with it off an
//! M5Stack CAN Unit, its input idling at 2.7 V, errors swamped the bus. The pin is `ESP_TWAI_TX` at build
//! time, or GPIO 5, as on M5Stack's Atomic CAN Base.

use std::thread;
use std::time::Duration;

use esp_idf_svc::sys::{esp, gpio_mode_t_GPIO_MODE_OUTPUT, gpio_reset_pin, gpio_set_direction, gpio_set_level};

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let tx: i32 = option_env!("ESP_TWAI_TX").and_then(|v| v.parse().ok()).unwrap_or(5);
    // SAFETY: the pin is this example's, and valid or the driver says so. High before it is an output.
    esp!(unsafe { gpio_reset_pin(tx) })?;
    esp!(unsafe { gpio_set_level(tx, 1) })?;
    esp!(unsafe { gpio_set_direction(tx, gpio_mode_t_GPIO_MODE_OUTPUT) })?;
    log::info!("holding GPIO {tx} high");
    loop {
        thread::sleep(Duration::from_mins(1));
    }
}
