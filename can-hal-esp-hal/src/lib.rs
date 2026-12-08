// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! [can-hal](can_hal) backends for the ESP32's CAN controllers, `no_std`,
//! over esp-hal's drivers (both unstable, so esp-hal's `unstable` feature):
//!
//! - [`twai`] (features `esp32`, `esp32s3`, `esp32c6`): the classic TWAI controller
//!   (an SJA1000-like core), over esp-hal 1.2's `twai` driver.
//! - [`canfd`] (feature `esp32c5`): the CAN FD controller (a CTU CAN FD core)
//!   of the ESP32-C5, over esp-hal's `canfd` driver, on its main branch only
//!   so far.
//!
//! A chip's feature picks its controller's backend (`twai` or `canfd`, set by
//! the chip features, not for use alone); a chip with the same controller is
//! one more feature once it has been run.
//!
//! Each channel confirms its transmissions: it implements can-hal's
//! [`ConfirmedTransmit`](can_hal::ConfirmedTransmit) and
//! [`ReceiveEvents`](can_hal::ReceiveEvents) (from our fork's `aeolionics`
//! branch), reporting each frame handed over once its transmission ends, in
//! the order handed over, among the frames received and the changes of bus
//! state. It also implements [`BusStatus`](can_hal::BusStatus) and
//! [`Statistics`](can_hal::Statistics), and the C5's
//! [`Filterable`](can_hal::Filterable). Recovery from bus-off is each
//! channel's `auto_recover` option or its own `recover`.
//!
//! The channel and the controller's interrupt handler share a `State`,
//! declared as a `static`; the application's handler calls its
//! `on_interrupt`, which stamps what happened with the [`Clock`] it is given.
//!
//! See the README for what's known not to work yet.

#![no_std]

#[cfg(not(any(feature = "esp32", feature = "esp32s3", feature = "esp32c5", feature = "esp32c6")))]
compile_error!("enable one chip feature: esp32, esp32s3, esp32c5 or esp32c6");

#[cfg(any(
    all(feature = "esp32", any(feature = "esp32s3", feature = "esp32c5", feature = "esp32c6")),
    all(feature = "esp32s3", any(feature = "esp32c5", feature = "esp32c6")),
    all(feature = "esp32c5", feature = "esp32c6")
))]
compile_error!("enable one chip feature only: esp32, esp32s3, esp32c5 or esp32c6");

mod shared;

#[cfg(feature = "canfd")]
pub mod canfd;

#[cfg(feature = "twai")]
pub mod twai;

pub use can_common::Clock;
