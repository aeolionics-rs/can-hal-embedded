// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! [can-hal](can_hal) backends for the ESP32's CAN controllers, `no_std`,
//! over esp-hal's drivers (both unstable, so esp-hal's `unstable` feature):
//!
//! - [`twai`] (feature `esp32s3`): the classic TWAI controller of the
//!   ESP32-S3, over esp-hal 1.2's `twai` driver.
//! - [`canfd`] (feature `esp32c5`): the CAN FD controller (a CTU CAN FD core)
//!   of the ESP32-C5, over esp-hal's `canfd` driver, on its main branch only
//!   so far.
//!
//! Each channel confirms its transmissions: it implements can-hal's
//! [`ConfirmedTransmit`](can_hal::ConfirmedTransmit) and
//! [`ReceiveEvents`](can_hal::ReceiveEvents) (from our fork's `aeolionics`
//! branch), reporting each frame handed over once its transmission ends, in
//! the order handed over, among the frames received and the changes of bus
//! state. It also implements [`BusStatus`](can_hal::BusStatus),
//! [`Recover`](can_hal::Recover) and [`Statistics`](can_hal::Statistics), and
//! the C5's [`Filterable`](can_hal::Filterable).
//!
//! The channel and the controller's interrupt handler share a `State`,
//! declared as a `static`; the application's handler calls its
//! `on_interrupt`, which stamps what happened with the [`Clock`] it is given.
//!
//! See the README for what's known not to work yet.

#![no_std]

#[cfg(not(any(feature = "esp32s3", feature = "esp32c5")))]
compile_error!("enable one chip feature: esp32s3 or esp32c5");

#[cfg(all(feature = "esp32s3", feature = "esp32c5"))]
compile_error!("enable one chip feature only: esp32s3 or esp32c5");

mod shared;

#[cfg(feature = "esp32c5")]
pub mod canfd;

#[cfg(feature = "esp32s3")]
pub mod twai;

pub use can_common::Clock;
