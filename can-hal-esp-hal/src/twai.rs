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
use core::future::poll_fn;
use core::task::{Poll, Waker};
use core::time::Duration;

use can_common::ordering::Cause;
use can_hal::{Abort, AbortError, AsyncReceiveEvents, BusErrorKind, BusState, BusStatistics, BusStatus, CanFrame, CanId, ConfirmedTransmit, ErrorCounters, Event, ReceiveEvents, Recover, Statistics, TransmitId, TryTransmitError};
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
/// The status register's error status: an error counter at the error warning
/// limit (96 unless changed).
const STATUS_ERROR_WARNING: u32 = 1 << 6;
/// The command register's clear-data-overrun bit, likewise.
const COMMAND_CLEAR_OVERRUN: u32 = 1 << 3;
/// The mode register's reset-mode bit, likewise.
const MODE_RESET: u32 = 1;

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
    /// Report each bus error as an [`Event::BusError`]. Off by default: on a
    /// faulty bus there can be thousands a second. They are counted
    /// ([`Statistics`]) either way.
    pub bus_errors: bool,
    /// Recover from bus-off by itself: on going bus-off, the channel starts
    /// the controller's recovery at once, from the interrupt handler. Off by
    /// default: the controller stays bus-off until [`Can::recover`].
    pub auto_recover: bool,
}

impl Options {
    /// The same, with self reception or not.
    #[must_use]
    pub const fn with_self_reception(mut self, self_reception: bool) -> Self {
        self.self_reception = self_reception;
        self
    }

    /// The same, reporting bus errors or not.
    #[must_use]
    pub const fn with_bus_errors(mut self, bus_errors: bool) -> Self {
        self.bus_errors = bus_errors;
        self
    }

    /// The same, recovering from bus-off by itself or not.
    #[must_use]
    pub const fn with_auto_recover(mut self, auto_recover: bool) -> Self {
        self.auto_recover = auto_recover;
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
    /// The ESP32 only: the frame in the transmit buffer, to send again if a
    /// reset of the controller cancels it ([`esp32::reset`]).
    #[cfg(feature = "esp32")]
    sending: Option<EspTwaiFrame>,
    /// Who waits for an event ([`AsyncReceiveEvents::wait_event`]).
    waker: Option<Waker>,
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
                options: Options {
                    self_reception: false,
                    bus_errors: false,
                    auto_recover: false,
                },
                #[cfg(feature = "esp32")]
                sending: None,
                waker: None,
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
        self.with(|inner| {
            inner.handle(&now);
            if !inner.shared.events.is_empty()
                && let Some(waker) = inner.waker.take()
            {
                waker.wake();
            }
        });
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
        #[cfg(feature = "esp32")]
        let mut spoiled = false;
        if int.bus_err_int_st().bit_is_set() {
            // Reading the capture arms it, and the interrupt, again.
            let capture = r.err_code_cap().read().bits();
            shared.bus_error(bus_error_kind(capture));
            #[cfg(feature = "esp32")]
            {
                spoiled = esp32::spoils_next_frame(capture);
            }
            #[cfg(not(feature = "esp32"))]
            let _ = capture;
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
                // Not sent: going bus-off ends the transmission with this
                // interrupt (seen on the ESP32), before the state is read.
                let _ = if r.status().read().bits() & STATUS_TX_COMPLETE != 0 {
                    shared.outstanding.finish(SLOT, Some(now.clone()))
                } else if twai.is_bus_off() {
                    shared.outstanding.give_up(SLOT, Cause::BusOff)
                } else {
                    shared.outstanding.finish(SLOT, None)
                };
            }
        }
        // The ESP32's receive errata: the controller is reset, losing the
        // frames in its FIFO, before any is read.
        #[cfg(feature = "esp32")]
        esp32::reset_if_needed(twai, shared, &mut self.sending, spoiled);
        loop {
            match twai.receive() {
                // The ESP32: an overrun while the FIFO is read can spoil the
                // frame just read, so it is dropped, and the controller reset.
                #[cfg(feature = "esp32")]
                Ok(_) if esp32::overrun() => {
                    shared.dropped();
                    esp32::reset_if_needed(twai, shared, &mut self.sending, false);
                    break;
                }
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
        let state = bus_state(twai, r.status().read().bits());
        if state == BusState::BusOff {
            // Going bus-off ends the transmission, unsent.
            let _ = shared.outstanding.give_up(SLOT, Cause::BusOff);
        }
        shared.report();
        if self.options.auto_recover {
            start_recovery(twai, self.controller);
        }
        shared.set_bus_state(state);
    }
}

/// The kind of bus error an error capture (the SJA1000's ECC) describes: its
/// type (bits 7-6: bit, form, stuff, other) and, for "other", the segment
/// (bits 4-0) it came in, where the acknowledgement slot is a missing
/// acknowledgement and the acknowledgement delimiter a CRC error.
const fn bus_error_kind(capture: u32) -> BusErrorKind {
    /// The segments of the acknowledgement slot and delimiter.
    const SEGMENT_ACK_SLOT: u32 = 25;
    const SEGMENT_ACK_DELIMITER: u32 = 27;
    match ((capture >> 6) & 0b11, capture & 0x1F) {
        (0b00, _) => BusErrorKind::Bit,
        (0b01, _) => BusErrorKind::Form,
        (0b10, _) => BusErrorKind::Stuff,
        (_, SEGMENT_ACK_SLOT) => BusErrorKind::Acknowledgement,
        (_, SEGMENT_ACK_DELIMITER) => BusErrorKind::Crc,
        _ => BusErrorKind::Other,
    }
}

/// The controller's bus state, with its status register reading `status`.
fn bus_state(twai: &Driver, status: u32) -> BusState {
    if twai.is_bus_off() {
        BusState::BusOff
    } else if twai.transmit_error_count() >= ERROR_PASSIVE || twai.receive_error_count() >= ERROR_PASSIVE {
        BusState::ErrorPassive
    } else if status & STATUS_ERROR_WARNING != 0 {
        BusState::ErrorWarning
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
            inner.shared.report_bus_errors = options.bus_errors;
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

    /// Starts the bus-off controller's recovery, and returns without waiting
    /// for it to finish: it rejoins the bus after 128 runs of 11 recessive
    /// bits, reported as a change of bus state.
    ///
    /// Going bus-off parks the controller in reset mode, and leaving that
    /// starts the recovery; if it isn't bus-off, or has left reset mode (its
    /// recovery is under way, as it is at once with
    /// [`Options::auto_recover`]), this does nothing. (On an ESP32, a second
    /// call of esp-hal's `initiate_recovery` during a recovery was measured
    /// not to restart it either; this keeps the contract without relying on
    /// that.)
    pub fn recover(&mut self) {
        let controller = self.controller;
        self.with(|twai, _, _| start_recovery(twai, controller));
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
                    #[cfg(feature = "esp32")]
                    {
                        inner.sending = Some(frame);
                    }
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

impl<C: Clock, const N: usize> AsyncReceiveEvents<CanFrame> for Can<C, N> {
    /// The interrupt handler wakes the wait once it has queued an event. On the
    /// ESP32 the wait also looks for a transmit interrupt the controller lost,
    /// as [`try_receive_event`](ReceiveEvents::try_receive_event) does, each
    /// time it is polled; on a bus otherwise quiet, that is at the next
    /// interrupt.
    ///
    /// # Errors
    ///
    /// Never.
    fn wait_event(&mut self) -> impl Future<Output = Result<(), Error>> + Send {
        let state = self.state;
        poll_fn(move |cx| {
            // The check and the waker in one critical section, which the
            // interrupt handler can't come between.
            state.with(|inner| {
                #[cfg(feature = "esp32")]
                if inner.shared.outstanding.unfinished().next().is_some() {
                    inner.handle(&C::now());
                }
                if inner.shared.events.is_empty() {
                    inner.waker = Some(cx.waker().clone());
                    Poll::Pending
                } else {
                    Poll::Ready(Ok(()))
                }
            })
        })
    }
}

impl<C: Clock, const N: usize> BusStatus for Can<C, N> {
    type Error = Error;

    fn bus_state(&self) -> Result<BusState, Error> {
        let controller = self.controller;
        Ok(self.with(|twai, _, _| bus_state(twai, regs!(controller).status().read().bits())))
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

    /// As [`Can::recover`].
    fn recover(&mut self) -> Result<(), Error> {
        Can::recover(self);
        Ok(())
    }
}

/// Starts the bus-off controller's recovery, if it is still in the reset mode
/// going bus-off put it in.
fn start_recovery(twai: &mut Driver, controller: Controller) {
    if starts_recovery(twai.is_bus_off(), regs!(controller).mode().read().bits()) {
        // The ESP32: receive errors after going bus-off can leave the receive
        // error counter non-zero, and recovery stalled.
        #[cfg(feature = "esp32")]
        if twai.receive_error_count() != 0 {
            esp32::clear_receive_errors();
        }
        twai.initiate_recovery();
    }
}

/// Whether [`Can::recover`] is to start recovery, by whether the
/// controller is bus-off and its mode register: still in the reset mode going
/// bus-off put it in.
const fn starts_recovery(bus_off: bool, mode: u32) -> bool {
    bus_off && mode & MODE_RESET != 0
}

impl<C: Clock, const N: usize> Statistics for Can<C, N> {
    type Error = Error;

    fn statistics(&self) -> Result<BusStatistics, Error> {
        Ok(self.state.with(|inner| inner.shared.statistics()))
    }
}

/// The ESP32's receive errata, worked around as ESP-IDF does it, by resetting
/// the controller (ESP-IDF's `TWAI_LL_HAS_RX_FRAME_ISSUE` and
/// `TWAI_LL_HAS_RX_FIFO_ISSUE`):
///
/// - A bus error in a received frame's data or CRC field, or an "other" error
///   at its ACK delimiter, can spoil the data of the next frame received.
/// - A receive FIFO overrun can leave the FIFO unrecoverable once its count of
///   frames reaches 64; ESP-IDF resets from 62. esp-hal 1.2.3 doesn't see
///   an overrun on the ESP32 (fixed on its main branch), so the overrun bit
///   is read here and an overrun resets the controller too.
///
/// A reset loses the frames in the FIFO, counted as dropped, and cancels the
/// frame being sent, which is sent again (or, if it was asked back, reported
/// [`Abort::Unconfirmed`]).
#[cfg(feature = "esp32")]
mod esp32 {
    use can_hal::Abort;
    use esp_hal::peripherals::{DPORT, TWAI0};
    use esp_hal::twai::EspTwaiFrame;

    use super::{Driver, MODE_RESET, SLOT, SLOTS, STATUS_TX_BUFFER_FREE, Shared};

    /// The error capture's direction bit, set for an error while receiving,
    /// its type field's "other" value, and its segments of a frame's data
    /// field, CRC sequence and ACK delimiter.
    const CAPTURE_RECEIVING: u32 = 1 << 5;
    const CAPTURE_TYPE_OTHER: u32 = 0b11;
    const SEGMENT_DATA: u32 = 10;
    const SEGMENT_CRC: u32 = 8;
    const SEGMENT_ACK_DELIMITER: u32 = 27;
    /// The status register's data-overrun bit.
    const STATUS_OVERRUN: u32 = 1 << 1;
    /// The count of frames in the receive FIFO at which ESP-IDF resets.
    const FIFO_COUNT_LIMIT: u32 = 62;

    /// Clears the receive error counter of a controller bus-off (ESP-IDF's
    /// `TWAI_LL_HAS_BUSOFF_REC_ISSUE`): receive errors around going bus-off
    /// can leave it non-zero, and recovery, which needs both counters at 0,
    /// then never finishes. Writing the transmit error counter 0 and then
    /// 255, in the reset mode going bus-off puts it in, takes it bus-off
    /// again, which clears the receive error counter. ESP-IDF does this on
    /// going bus-off, in its interrupt handler; the counter was seen to rise
    /// again after that, so [`Can::recover`](super::Can::recover) does it,
    /// just before the recovery starts. The interrupt going bus-off
    /// again raises is left to the handler, which finds the state unchanged.
    pub(super) fn clear_receive_errors() {
        let r = TWAI0::regs();
        // SAFETY: the error counters can be written in reset mode, which
        // going bus-off sets.
        unsafe {
            r.tx_err_cnt().write(|w| w.bits(0));
            r.tx_err_cnt().write(|w| w.bits(255));
        }
    }

    /// Whether the receive FIFO has overrun since the controller was last reset.
    pub(super) fn overrun() -> bool {
        TWAI0::regs().status().read().bits() & STATUS_OVERRUN != 0
    }

    /// Whether a bus error, by its capture, can have spoiled the next frame.
    pub(super) fn spoils_next_frame(capture: u32) -> bool {
        let segment = capture & 0x1F;
        let other = (capture >> 6) & 0b11 == CAPTURE_TYPE_OTHER;
        capture & CAPTURE_RECEIVING != 0 && (segment == SEGMENT_DATA || segment == SEGMENT_CRC || (segment == SEGMENT_ACK_DELIMITER && other))
    }

    /// Resets the controller if a bus error has `spoiled` the next frame, or
    /// its receive FIFO has overrun or holds too many frames.
    pub(super) fn reset_if_needed<F, T: Clone, const N: usize>(twai: &mut Driver, shared: &mut Shared<F, T, N, SLOTS>, sending: &mut Option<EspTwaiFrame>, spoiled: bool) {
        let r = TWAI0::regs();
        let status = r.status().read().bits();
        let count = r.rx_message_cnt().read().bits() & 0x7F;
        let overran = status & STATUS_OVERRUN != 0;
        if !(spoiled || overran || count >= FIFO_COUNT_LIMIT) {
            return;
        }
        // A frame in the transmit buffer is cancelled by the reset.
        let cancelled = status & STATUS_TX_BUFFER_FREE == 0;
        reset();
        if overran {
            shared.overrun();
        }
        for _ in 0..count {
            shared.dropped();
        }
        if cancelled {
            if shared.withdrawn.take().is_some() {
                // Cut off, if it had started: it may have gone, just.
                shared.finish_withdrawn(SLOT, Abort::Unconfirmed);
            } else if let Some(frame) = sending.as_ref() {
                // As ESP-IDF does: should it have finished just before the
                // reset, it goes twice.
                let _ = twai.transmit(frame);
            }
        }
    }

    /// Resets the controller and sets it up again as it was: its mode,
    /// interrupt enables, bit timing, error warning limit, acceptance filter
    /// and error counters, which the reset clears.
    fn reset() {
        let r = TWAI0::regs();
        // In reset mode, the controller stops, and its configuration can be
        // read and written.
        // SAFETY: setting the reset-mode bit, the others as they are.
        r.mode().modify(|m, w| unsafe { w.bits(m.bits() | MODE_RESET) });
        let mode = r.mode().read().bits();
        let enables = r.int_ena().read().bits();
        let timing = [r.bus_timing_0().read().bits(), r.bus_timing_1().read().bits()];
        let warning = r.err_warning_limit().read().bits();
        // In reset mode, the data registers 0 to 7 are the acceptance code and
        // mask.
        let filter: [u32; 8] = core::array::from_fn(|i| r.data(i).read().bits());
        let errors = [r.rx_err_cnt().read().bits(), r.tx_err_cnt().read().bits()];
        let divider = r.clock_divider().read().bits();
        DPORT::regs().perip_rst_en().modify(|_, w| w.twai_rst().set_bit());
        DPORT::regs().perip_rst_en().modify(|_, w| w.twai_rst().clear_bit());
        // SAFETY: writes, in reset mode, of the values read above, the clock
        // divider first, as it holds the extended layout the others are in.
        unsafe {
            r.mode().modify(|m, w| w.bits(m.bits() | MODE_RESET));
            r.clock_divider().write(|w| w.bits(divider));
            r.bus_timing_0().write(|w| w.bits(timing[0]));
            r.bus_timing_1().write(|w| w.bits(timing[1]));
            r.err_warning_limit().write(|w| w.bits(warning));
            for (i, value) in filter.iter().enumerate() {
                r.data(i).write(|w| w.bits(*value));
            }
            r.rx_err_cnt().write(|w| w.bits(errors[0]));
            r.tx_err_cnt().write(|w| w.bits(errors[1]));
            r.int_ena().write(|w| w.bits(enables));
            r.mode().write(|w| w.bits(mode));
            r.mode().write(|w| w.bits(mode & !MODE_RESET));
        }
        // What the reset raised, read and so cleared.
        let _ = r.int_raw().read();
    }
}
