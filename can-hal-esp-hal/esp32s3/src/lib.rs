// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What the S3's programs share: the clock they give the channel, and the
//! bit timing of a classic bus at 250 kbit/s.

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
