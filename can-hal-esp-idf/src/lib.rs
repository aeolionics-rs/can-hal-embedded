// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The ESP32's on-chip CAN controller (TWAI), for std Rust on ESP-IDF 5.5 or later: frames in and
//! out, each timed on the chip's monotonic clock in its interrupt handler; the controller's error
//! state, with recovery from bus-off; and counts of what it received, sent, dropped and failed.
//!
//! It knows nothing of the protocols above CAN, such as J1939: those are for whoever uses it.
//!
//! A firmware using it should set `CONFIG_TWAI_ISR_CACHE_SAFE=y`, so the driver's interrupt runs
//! while flash is written; this crate's interrupt callbacks are in IRAM for it.
//!
//! [`ConfirmedChannel`] offers the controller through `can-hal`'s traits, as a confirmed channel:
//! each frame reported once its transmission ends, among the frames received. A sender that keeps
//! frames waiting for it, each with a tag of its own, keeps them in a queue of its own over it.

mod chip;
mod confirmed;
mod driver;
pub mod executor;
mod frame;

pub use chip::TX_BUFFERS;
pub use confirmed::{ChannelFrame, ConfirmedChannel, REPORT_LIMIT};
pub use driver::{Config, FILTERS, Mode, Received, State, Status, TX_SLOTS, TooManyFilters, Twai};
pub use frame::{FD_BRS, FD_ESI, Frame, Kind, MAX_DATA_LEN};

/// The time on the chip's monotonic clock (`esp_timer`), in microseconds since boot: the clock of
/// [`Received`]'s times.
#[must_use]
pub fn now_us() -> u64 {
    // SAFETY: reads the timer; no preconditions.
    let now = unsafe { esp_idf_svc::sys::esp_timer_get_time() };
    u64::try_from(now).unwrap_or(0)
}
