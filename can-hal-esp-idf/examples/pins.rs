// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Says which of the two pins wired to a transceiver is its RXD, only reading them, with a pull-up:
//! with another device sending (`cangen can0 -g 50 -e -I 1CFFF3F1 -L 8 -D i`), that is the pin that
//! changes. Never a pull-down: on the transceiver's TXD it asks for dominant, and on the bench that was
//! followed by errors on other devices. The pins are `ESP_TWAI_TX` and `ESP_TWAI_RX` at build time, or
//! GPIO 5 and 6, as on M5Stack's Atomic CAN Base.

use std::thread;
use std::time::Duration;

use can_hal_esp_idf::now_us;
use esp_idf_svc::sys::{esp, gpio_get_level, gpio_mode_t_GPIO_MODE_INPUT, gpio_pull_mode_t_GPIO_PULLUP_ONLY, gpio_reset_pin, gpio_set_direction, gpio_set_pull_mode};

const SAMPLE_FOR_US: u64 = 2_000_000;

/// What a pin did while it was read.
#[derive(Clone, Copy, Default)]
struct Seen {
    samples: u32,
    low: u32,
    changes: u32,
    last: i32,
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let pin = |var: Option<&str>, default| var.and_then(|v| v.parse().ok()).unwrap_or(default);
    let pins: [i32; 2] = [pin(option_env!("ESP_TWAI_TX"), 5), pin(option_env!("ESP_TWAI_RX"), 6)];
    for pin in pins {
        // SAFETY: the pins are this example's, and valid or the driver says so.
        esp!(unsafe { gpio_reset_pin(pin) })?;
        esp!(unsafe { gpio_set_pull_mode(pin, gpio_pull_mode_t_GPIO_PULLUP_ONLY) })?;
        esp!(unsafe { gpio_set_direction(pin, gpio_mode_t_GPIO_MODE_INPUT) })?;
    }
    thread::sleep(Duration::from_millis(20));
    let mut seen = [Seen::default(); 2];
    for (one, pin) in seen.iter_mut().zip(pins) {
        // SAFETY: reads the pin's level.
        one.last = unsafe { gpio_get_level(pin) };
    }
    let end = now_us() + SAMPLE_FOR_US;
    while now_us() < end {
        for (one, pin) in seen.iter_mut().zip(pins) {
            // SAFETY: as above.
            let level = unsafe { gpio_get_level(pin) };
            one.samples += 1;
            one.low += u32::from(level == 0);
            one.changes += u32::from(level != one.last);
            one.last = level;
        }
    }
    for (one, pin) in seen.iter().zip(pins) {
        log::info!("GPIO {pin}: {} samples, {} low, {} changes, ends {}", one.samples, one.low, one.changes, one.last);
    }
    Ok(())
}
