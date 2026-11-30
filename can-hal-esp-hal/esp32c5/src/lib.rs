// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What the C5's programs share: the clock they give the channel, the bit
//! timing of a classic bus at 250 kbit/s, and that of an FD bus at 500 kbit/s
//! and 2 Mbit/s.

#![no_std]

use core::time::Duration;

use can_hal_esp_hal::Clock;
use esp_hal::canfd::Timing;
use esp_hal::time::Instant;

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

/// The function clock, the default PLL clock on the C5.
pub const CLOCK_HZ: u32 = 80_000_000;

/// 250 kbit/s from 80 MHz: 20 to the quantum, 16 quanta to the bit, sampled
/// after 14 of them (87.5%).
pub const NOMINAL_250K: Timing = Timing {
    baud_rate_prescaler: 20,
    propagation_segment: 7,
    phase_segment_1: 6,
    phase_segment_2: 2,
    sync_jump_width: 2,
};

/// 500 kbit/s from 80 MHz: 10 to the quantum, 16 quanta to the bit, sampled
/// after 14 of them (87.5%).
pub const NOMINAL_500K: Timing = Timing {
    baud_rate_prescaler: 10,
    propagation_segment: 7,
    phase_segment_1: 6,
    phase_segment_2: 2,
    sync_jump_width: 2,
};

/// A 2 Mbit/s data phase from 80 MHz: 2 to the quantum, 20 quanta to the bit,
/// sampled after 15 of them (75%).
pub const DATA_2M: Timing = Timing {
    baud_rate_prescaler: 2,
    propagation_segment: 7,
    phase_segment_1: 7,
    phase_segment_2: 5,
    sync_jump_width: 4,
};
