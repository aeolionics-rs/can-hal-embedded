// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The classic TWAI controller (CAN 2.0; the ESP32's and the ESP32-S3's, and
//! the ESP32-C6's two) as a can-hal channel with confirmed transmission, over
//! esp-hal 1.2's `twai` driver. On the ESP32, see the README for the errata
//! not yet worked around.
//!
//! The application builds esp-hal's [`TwaiConfiguration`] (bit rate, mode,
//! pins, acceptance filter), and hands it to [`Can::new`] with the
//! [`Controller`] it was built for, a [`State`] and an interrupt handler that
//! calls [`State::on_interrupt`]:
//!
//! ```ignore
//! static STATE: State<MyClock, 32> = State::new();
//!
//! #[esp_hal::handler]
//! fn on_twai() {
//!     STATE.on_interrupt();
//! }
//!
//! let config = TwaiConfiguration::new(peripherals.TWAI0, rx, tx, BaudRate::B250K, TwaiMode::Normal);
//! let mut can = Can::new(config, Controller::Twai0, &STATE, on_twai, Options::default())?;
//! ```
//!
//! # What esp-hal leaves out
//!
//! esp-hal's blocking driver sends and receives frames but keeps the
//! controller's interrupts to itself (`listen` is on a private trait), and
//! doesn't say whether a transmission succeeded or abort one. The channel
//! reaches those through the register block esp-hal exposes
//! (`peripherals::TWAI0::regs()`, and `TWAI1`'s): it enables the interrupts,
//! reads and so clears their status, reads the transmission-complete bit, and
//! aborts. esp-hal's driver doesn't say which controller it drives, so the
//! channel is told ([`Controller`]).
//!
//! # Limits
//!
//! - One transmit buffer, so one frame in the controller at a time
//!   ([`capacity`](ConfirmedTransmit::capacity) 1).
//! - A receive FIFO of 64 bytes, a handful of frames, so the interrupt
//!   handler must run promptly.
//! - The acceptance filter is set in the configuration only (the controller
//!   must be in reset mode to change it), so the channel isn't
//!   [`Filterable`](can_hal::Filterable).
//! - Frames are stamped in the interrupt handler with the [`Clock`]: the
//!   controller has no timestamps of its own.

use core::cell::RefCell;
use core::fmt;
use core::time::Duration;

use can_hal::{Abort, AbortError, BusState, BusStatistics, BusStatus, CanFrame, CanId, ConfirmedTransmit, ErrorCounters, Event, ReceiveEvents, Recover, Statistics, TransmitId, TryTransmitError};
use critical_section::Mutex;
use esp_hal::Blocking;
use esp_hal::interrupt::InterruptHandler;
use esp_hal::peripherals::TWAI0;
#[cfg(feature = "esp32c6")]
use esp_hal::peripherals::TWAI1;
use esp_hal::twai::{self as hal, EspTwaiError, EspTwaiFrame, ExtendedId, Id, StandardId, Twai, TwaiConfiguration};

use crate::Clock;
use crate::shared::Shared;

/// The controller's one transmit buffer.
const SLOTS: usize = 1;

/// The transmit buffer's slot in the outstanding transmissions.
const SLOT: u8 = 0;

/// An error counter at or above this is error passive.
const ERROR_PASSIVE: u8 = 128;

/// Bits of the status register: the transmit buffer free, the last
/// transmission complete, and the controller transmitting (arbitration
/// included). Every classic TWAI has the SJA1000's layout, though the chips'
/// PACs name the fields differently, so they are read by bit.
const STATUS_TX_BUFFER_FREE: u32 = 1 << 2;
const STATUS_TX_COMPLETE: u32 = 1 << 3;
const STATUS_TRANSMITTING: u32 = 1 << 5;
/// The command register's clear-data-overrun bit, likewise.
const COMMAND_CLEAR_OVERRUN: u32 = 1 << 3;

/// esp-hal's driver, as the channel holds it.
pub type Driver = Twai<'static, Blocking>;

/// Which of the chip's TWAI controllers a channel drives: the one its
/// [`TwaiConfiguration`] was built with (`peripherals.TWAI0` for
/// [`Twai0`](Self::Twai0)).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Controller {
    /// The first, and on the ESP32-S3 the only one.
    Twai0,
    /// The ESP32-C6's second.
    #[cfg(feature = "esp32c6")]
    Twai1,
}

/// The registers of a [`Controller`], for what esp-hal's driver keeps to
/// itself. A macro, as esp-hal's register block type is its PAC's, which it
/// doesn't export: each arm gives the same type, so it needn't be named.
macro_rules! regs {
    ($controller:expr) => {
        match $controller {
            Controller::Twai0 => TWAI0::regs(),
            #[cfg(feature = "esp32c6")]
            Controller::Twai1 => TWAI1::regs(),
        }
    };
}

/// The errors of this backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// The [`State`] already serves a channel.
    StateInUse,
    /// esp-hal's driver reported an error.
    Driver(EspTwaiError),
    /// A frame esp-hal's driver can't send.
    InvalidFrame,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::StateInUse => f.write_str("the state already serves a channel"),
            Self::Driver(error) => write!(f, "the TWAI driver reported {error:?}"),
            Self::InvalidFrame => f.write_str("a frame the driver can't send"),
        }
    }
}

impl core::error::Error for Error {}

/// How the channel sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct Options {
    /// Send every frame with self reception, so that the controller receives
    /// its own frames too: for `TwaiMode::SelfTest`, where nothing else on the
    /// bus is needed.
    pub self_reception: bool,
}

impl Options {
    /// The same, with self reception or not.
    #[must_use]
    pub const fn with_self_reception(mut self, self_reception: bool) -> Self {
        self.self_reception = self_reception;
        self
    }
}

/// The state a [`Can`] channel shares with its interrupt handler, with room
/// for `N` events. Declare one per controller as a `static`, give it to
/// [`Can::new`], and call [`on_interrupt`](Self::on_interrupt) from the
/// controller's interrupt handler.
pub struct State<C: Clock, const N: usize> {
    inner: Mutex<RefCell<Inner<C::Instant, N>>>,
}

struct Inner<T, const N: usize> {
    twai: Option<Driver>,
    /// The controller it drives, once it has one.
    controller: Controller,
    shared: Shared<CanFrame, T, N, SLOTS>,
    options: Options,
}

impl<C: Clock, const N: usize> State<C, N> {
    /// A state with no controller yet.
    ///
    /// # Panics
    ///
    /// When `N` is 1 or less, too few for the transmission report: at compile
    /// time when the state is a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            inner: Mutex::new(RefCell::new(Inner {
                twai: None,
                controller: Controller::Twai0,
                shared: Shared::new(),
                options: Options { self_reception: false },
            })),
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut Inner<C::Instant, N>) -> R) -> R {
        critical_section::with(|cs| f(&mut self.inner.borrow_ref_mut(cs)))
    }

    /// Handles the controller's interrupts: transmissions finished, frames
    /// received, receive overruns, bus errors, lost arbitration and changes of
    /// error state. Call it from the controller's interrupt handler.
    pub fn on_interrupt(&self) {
        let now = C::now();
        self.with(|inner| inner.handle(&now));
    }
}

impl<C: Clock, const N: usize> Default for State<C, N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Turns the controller's interrupts off and clears any pending. Its enables
/// survive a chip reset, so a program before this one may have left them on.
fn quiet_interrupts(controller: Controller) {
    enable_interrupts(controller, false);
    let _ = regs!(controller).int_raw().read();
}

/// Enables the interrupts the channel handles, or none.
fn enable_interrupts(controller: Controller, on: bool) {
    regs!(controller).int_ena().write(|w| {
        w.rx_int_ena().bit(on);
        w.tx_int_ena().bit(on);
        w.err_warn_int_ena().bit(on);
        w.overrun_int_ena().bit(on);
        w.err_passive_int_ena().bit(on);
        w.arb_lost_int_ena().bit(on);
        w.bus_err_int_ena().bit(on)
    });
}

impl<T: Clone, const N: usize> Inner<T, N> {
    /// Takes in whatever has happened, stamping it `now`.
    fn handle(&mut self, now: &T) {
        let Some(twai) = self.twai.as_mut() else {
            // Not ours yet, or no longer: an interrupt left unread would fire
            // again at once, for ever.
            quiet_interrupts(self.controller);
            return;
        };
        let shared = &mut self.shared;
        // The registers, for what esp-hal's blocking driver keeps to itself.
        let r = regs!(self.controller);
        // Reading the interrupt register clears it, all but the receive
        // interrupt, which lasts while the FIFO holds a frame.
        let int = r.int_raw().read();
        if int.bus_err_int_st().bit_is_set() {
            shared.counts.bus_error();
            // Reading the capture arms it, and the interrupt, again.
            let _ = r.err_code_cap().read();
        }
        if int.arb_lost_int_st().bit_is_set() {
            shared.arbitration_lost = shared.arbitration_lost.wrapping_add(1);
            let _ = r.arb_lost_cap().read();
        }
        // The ESP32 can lose a transmit interrupt that comes on the clock cycle
        // the interrupt register is read (ESP-IDF's
        // `TWAI_LL_HAS_INTR_LOST_ISSUE`): a frame outstanding with the buffer
        // free has finished all the same, as ESP-IDF's driver takes it.
        #[cfg(feature = "esp32")]
        let transmitted = int.tx_int_st().bit_is_set() || (r.status().read().bits() & STATUS_TX_BUFFER_FREE != 0 && shared.outstanding.unfinished().next().is_some());
        #[cfg(not(feature = "esp32"))]
        let transmitted = int.tx_int_st().bit_is_set();
        if transmitted {
            // The buffer is free again. A frame asked back: the controller
            // marks the transmission complete on an abort whether or not it
            // went (seen on the bus), so what `abort` saw says. Otherwise sent
            // if the controller says the transmission completed, or given up.
            if let Some(abort) = shared.withdrawn.take() {
                shared.finish_withdrawn(SLOT, abort);
            } else {
                let sent = r.status().read().bits() & STATUS_TX_COMPLETE != 0;
                let _ = shared.outstanding.finish(SLOT, sent.then(|| now.clone()));
            }
        }
        loop {
            match twai.receive() {
                Ok(frame) => match decode(&frame) {
                    Some(frame) => shared.received(frame, now.clone()),
                    None => shared.dropped(),
                },
                Err(nb::Error::Other(EspTwaiError::EmbeddedHAL(hal::ErrorKind::Overrun))) => {
                    shared.overrun();
                    twai.clear_receive_fifo();
                    // SAFETY: the command register is write-only, each bit a
                    // command: this one clears the overrun and nothing else.
                    r.cmd().write(|w| unsafe { w.bits(COMMAND_CLEAR_OVERRUN) });
                    break;
                }
                Err(_) => break,
            }
        }
        let state = bus_state(twai);
        if state == BusState::BusOff {
            // Going bus-off ends the transmission, unsent.
            let _ = shared.outstanding.finish(SLOT, None);
        }
        shared.report();
        shared.set_bus_state(state);
    }
}

/// The controller's bus state.
fn bus_state(twai: &Driver) -> BusState {
    if twai.is_bus_off() {
        BusState::BusOff
    } else if twai.transmit_error_count() >= ERROR_PASSIVE || twai.receive_error_count() >= ERROR_PASSIVE {
        BusState::ErrorPassive
    } else {
        BusState::ErrorActive
    }
}

/// The frame to send for `frame`. A DLC of 9 to 15 goes as 8: esp-hal's
/// frames take a data frame's DLC from its length.
fn encode(frame: &CanFrame, options: Options) -> Option<EspTwaiFrame> {
    let id: Id = match frame.id() {
        CanId::Standard(id) => StandardId::new(id)?.into(),
        CanId::Extended(id) => ExtendedId::new(id)?.into(),
    };
    if frame.is_remote_frame() {
        EspTwaiFrame::new_remote(id, frame.dlc().min(8))
    } else if options.self_reception {
        EspTwaiFrame::new_self_reception(id, frame.data())
    } else {
        EspTwaiFrame::new(id, frame.data())
    }
}

/// The can-hal frame for a frame received, its DLC kept.
fn decode(frame: &EspTwaiFrame) -> Option<CanFrame> {
    let id = match frame.identifier() {
        Id::Standard(id) => CanId::Standard(id.as_raw()),
        Id::Extended(id) => CanId::Extended(id.as_raw()),
    };
    if frame.is_remote_request() {
        CanFrame::new_remote(id, frame.data_length_code())
    } else {
        CanFrame::new_with_dlc(id, frame.data(), frame.data_length_code())
    }
}

/// A TWAI channel with confirmed transmission.
pub struct Can<C: Clock + 'static, const N: usize> {
    state: &'static State<C, N>,
    controller: Controller,
}

impl<C: Clock, const N: usize> Can<C, N> {
    /// Starts the controller and binds it to `state`, with `handler` (which
    /// calls [`State::on_interrupt`]) as its interrupt handler. `controller`
    /// is the one `config` was built with: esp-hal's driver doesn't say, and
    /// the channel reads and writes its registers.
    ///
    /// # Errors
    ///
    /// [`Error::StateInUse`] if `state` already serves a channel.
    pub fn new(mut config: TwaiConfiguration<'static, Blocking>, controller: Controller, state: &'static State<C, N>, handler: InterruptHandler, options: Options) -> Result<Self, Error> {
        if state.with(|inner| inner.twai.is_some()) {
            return Err(Error::StateInUse);
        }
        quiet_interrupts(controller);
        config.set_interrupt_handler(handler);
        let twai = config.start();
        let now = C::now();
        state.with(|inner| {
            inner.twai = Some(twai);
            inner.controller = controller;
            inner.options = options;
            enable_interrupts(controller, true);
            // Frames received before the interrupts were on raise none.
            inner.handle(&now);
        });
        Ok(Self { state, controller })
    }

    /// Stops listening and gives back esp-hal's driver, still on the bus.
    /// Transmissions not yet reported are forgotten.
    ///
    /// # Panics
    ///
    /// Never: the channel holds the driver while it exists.
    #[must_use]
    pub fn release(self) -> Driver {
        self.state.with(|inner| {
            enable_interrupts(inner.controller, false);
            inner.shared = Shared::new();
            inner.twai.take().expect("the channel holds the driver")
        })
    }

    fn with<R>(&self, f: impl FnOnce(&mut Driver, &mut Shared<CanFrame, C::Instant, N, SLOTS>, Options) -> R) -> R {
        self.state.with(|inner| {
            let options = inner.options;
            let twai = inner.twai.as_mut().expect("the channel holds the driver");
            f(twai, &mut inner.shared, options)
        })
    }
}

impl<C: Clock, const N: usize> ConfirmedTransmit<CanFrame> for Can<C, N> {
    type Error = Error;

    fn capacity(&self) -> usize {
        SLOTS
    }

    fn try_transmit(&mut self, frame: &CanFrame) -> Result<TransmitId, TryTransmitError<Error>> {
        let now = C::now();
        let options = self.state.with(|inner| inner.options);
        let frame = encode(frame, options).ok_or(TryTransmitError::Backend(Error::InvalidFrame))?;
        self.state.with(|inner| {
            // Take in what has finished, so that its report is queued.
            inner.handle(&now);
            let twai = inner.twai.as_mut().expect("the channel holds the driver");
            let shared = &mut inner.shared;
            if !shared.has_room(SLOTS) {
                return Err(TryTransmitError::Full);
            }
            match twai.transmit(&frame) {
                Ok(()) => {
                    let id = shared.take_id();
                    shared.outstanding.push(id, SLOT);
                    Ok(id)
                }
                Err(nb::Error::WouldBlock) => Err(TryTransmitError::Full),
                Err(nb::Error::Other(error)) => Err(TryTransmitError::Backend(Error::Driver(error))),
            }
        })
    }

    /// Asks the controller to abort the frame in its buffer, which it does
    /// only if the frame hasn't started. The controller marks the
    /// transmission complete either way, so the frame is reported
    /// [`Abort::Confirmed`](can_hal::Abort::Confirmed) only if it wasn't
    /// transmitting just before the abort and the buffer was free just after
    /// (on the bus, none of those went), and otherwise
    /// [`Abort::Unconfirmed`](can_hal::Abort::Unconfirmed): it may yet win
    /// arbitration and go, or lose it and be dropped.
    fn abort(&mut self, id: TransmitId) -> Result<(), AbortError<Error>> {
        let controller = self.controller;
        self.with(|_, shared, _| {
            if shared.outstanding.request_abort(id).is_none() {
                return;
            }
            let r = regs!(controller);
            let before = r.status().read().bits();
            // Finished already: its interrupt says how.
            if before & STATUS_TX_BUFFER_FREE != 0 {
                return;
            }
            r.cmd().write(|w| w.abort_tx().set_bit());
            let after = r.status().read().bits();
            let withdrawn = before & STATUS_TRANSMITTING == 0 && after & STATUS_TX_BUFFER_FREE != 0;
            shared.withdrawn = Some(if withdrawn { Abort::Confirmed } else { Abort::Unconfirmed });
        });
        Ok(())
    }
}

impl<C: Clock, const N: usize> ReceiveEvents<CanFrame> for Can<C, N> {
    type Error = Error;
    type Timestamp = C::Instant;

    fn receive_event(&mut self) -> Result<Event<CanFrame, C::Instant>, Error> {
        loop {
            if let Some(event) = self.try_receive_event()? {
                return Ok(event);
            }
            core::hint::spin_loop();
        }
    }

    fn try_receive_event(&mut self) -> Result<Option<Event<CanFrame, C::Instant>>, Error> {
        // On the ESP32 a lost transmit interrupt raises none to look again
        // (see `Inner::handle`), so with a frame outstanding, look here.
        #[cfg(feature = "esp32")]
        self.state.with(|inner| {
            if inner.shared.outstanding.unfinished().next().is_some() {
                inner.handle(&C::now());
            }
        });
        Ok(self.with(|_, shared, _| shared.events.pop()))
    }

    fn receive_event_timeout(&mut self, timeout: Duration) -> Result<Option<Event<CanFrame, C::Instant>>, Error> {
        let deadline = C::deadline(timeout);
        loop {
            if let Some(event) = self.try_receive_event()? {
                return Ok(Some(event));
            }
            if C::has_passed(&deadline) {
                return Ok(None);
            }
            core::hint::spin_loop();
        }
    }
}

impl<C: Clock, const N: usize> BusStatus for Can<C, N> {
    type Error = Error;

    fn bus_state(&self) -> Result<BusState, Error> {
        Ok(self.with(|twai, _, _| bus_state(twai)))
    }

    fn error_counters(&self) -> Result<ErrorCounters, Error> {
        Ok(self.with(|twai, _, _| ErrorCounters {
            transmit: twai.transmit_error_count(),
            receive: twai.receive_error_count(),
        }))
    }
}

impl<C: Clock, const N: usize> Recover for Can<C, N> {
    type Error = Error;

    /// Starts the bus-off controller's recovery, after 128 runs of 11
    /// recessive bits; does nothing if it isn't bus-off.
    fn recover(&mut self) -> Result<(), Error> {
        self.with(|twai, _, _| twai.initiate_recovery());
        Ok(())
    }
}

impl<C: Clock, const N: usize> Statistics for Can<C, N> {
    type Error = Error;

    fn statistics(&self) -> Result<BusStatistics, Error> {
        Ok(self.state.with(|inner| inner.shared.statistics()))
    }
}
