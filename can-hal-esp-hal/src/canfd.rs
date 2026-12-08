// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The ESP32-C5's CAN FD controller, a CTU CAN FD core, as a can-hal channel
//! with confirmed transmission, over esp-hal's `canfd` driver.
//!
//! The application builds and configures esp-hal's [`CanFd`] (bit timing,
//! mode, pins), and hands it to [`Can::new`] with a [`State`] and an
//! interrupt handler that calls [`State::on_interrupt`]:
//!
//! ```ignore
//! static STATE: State<MyClock, 32> = State::new();
//!
//! #[esp_hal::handler]
//! fn on_can() {
//!     STATE.on_interrupt();
//! }
//!
//! let can = CanFd::new(peripherals.TWAI0, Config::default())?.with_rx(rx).with_tx(tx);
//! let mut can = Can::new(can, &STATE, on_can)?;
//! ```
//!
//! # Frame type
//!
//! A channel carries the frame type of its [`State`] ([`ChannelFrame`]):
//! [`Frame`], the default, for classic and FD frames, or [`CanFrame`] for
//! classic frames only, whose events take less room. A channel of `Frame`s
//! also transmits `CanFrame`s. A channel of `CanFrame`s on a controller
//! configured for FD reads a bus that also carries FD frames: it receives
//! them, as the protocol asks, and counts each as received and dropped.
//!
//! # Order
//!
//! The core has several transmit buffers and sends the armed one of highest
//! priority, the lowest-numbered among equals, whatever order they were
//! armed in. To keep frames in the order handed over, the channel gives the
//! oldest unfinished transmission the highest priority and each later one the
//! next lower, raising them as older ones finish, oldest first, so that the
//! order holds at every step. There are eight priorities, so up to eight
//! frames can be in the controller at once.
//!
//! # Retransmission
//!
//! [`Can::new`] sets the core to retransmit each frame until it is sent, as
//! CAN does and as can-hal's [`Failure::GaveUp`](can_hal::Failure) expects
//! (single-shot or bus-off only). esp-hal's default is a limit of three, and
//! the core counts a lost arbitration as an attempt, so a frame from a high
//! source address was dropped whenever several nodes answered a request at
//! once: on a NMEA 2000 bus, everyone's Product Information when a node
//! joins and asks for it.
//!
//! # Timestamps
//!
//! Frames received and transmissions sent are stamped in the interrupt
//! handler with the [`Clock`], not with the core's own timestamps (which it
//! gives received frames only). Frames that finish between two interrupts
//! are taken transmissions first, then frames received, so their order among
//! each other is the handler's, not the bus's.

use core::cell::RefCell;
use core::fmt;
use core::future::poll_fn;
use core::task::{Poll, Waker};
use core::time::Duration;

use can_common::ordering::Cause;
use can_hal::{
    AbortError, AsyncReceiveEvents, BusErrorKind, BusState, BusStatistics, BusStatus, CanFdFrame, CanFrame, CanId, ConfirmedTransmit, ErrorCounters, Event, Filter, Filterable, Frame, ReceiveEvents, Recover, Statistics, TransmitId, TryTransmitError,
};
use critical_section::Mutex;
use esp_hal::Blocking;
use esp_hal::canfd::{self as hal, CanFd, CanFdInterrupt, ErrorState, ExtendedId, Id, MAX_TX_PRIORITY, MaskFilter, MaskFilterConfig, StandardId, TxBufferState};
use esp_hal::interrupt::InterruptHandler;

use crate::Clock;
use crate::shared::Shared;

/// The most transmit buffers a CTU CAN FD core has, and the number of
/// priorities it gives them: the most frames in the controller at once.
const SLOTS: usize = 8;

/// The interrupts the channel handles.
fn interrupts() -> enumset::EnumSet<CanFdInterrupt> {
    CanFdInterrupt::RxFrame | CanFdInterrupt::TxDone | CanFdInterrupt::FaultStateChanged | CanFdInterrupt::ErrorWarning | CanFdInterrupt::DataOverrun | CanFdInterrupt::BusError | CanFdInterrupt::ArbitrationLost
}

/// How the channel reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct Options {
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

/// esp-hal's driver, as the channel holds it.
pub type Driver = CanFd<'static, Blocking>;

/// The errors of this backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// The [`State`] already serves a channel.
    StateInUse,
    /// esp-hal's driver reported an error.
    Driver(hal::Error),
    /// esp-hal's driver refused the configuration the channel needs.
    Config(hal::ConfigError),
    /// A frame esp-hal's driver can't send.
    InvalidFrame,
    /// More filters than the controller's three mask filters: none were
    /// applied, and the channel accepts everything.
    TooManyFilters,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::StateInUse => f.write_str("the state already serves a channel"),
            Self::Driver(error) => error.fmt(f),
            Self::Config(error) => error.fmt(f),
            Self::InvalidFrame => f.write_str("a frame the driver can't send"),
            Self::TooManyFilters => f.write_str("more filters than the controller's three"),
        }
    }
}

impl core::error::Error for Error {}

/// A frame type a channel carries, by can-hal's conversions: [`Frame`],
/// classic or FD, or [`CanFrame`], classic only. A frame received that
/// doesn't convert (an FD frame, to a channel of `CanFrame`s) is dropped and
/// counted.
pub trait ChannelFrame: TryFrom<Frame> + Into<Frame> + Clone + Send + 'static {}

impl<F: TryFrom<Frame> + Into<Frame> + Clone + Send + 'static> ChannelFrame for F {}

/// The state a [`Can`] channel shares with its interrupt handler, with room
/// for `N` events of frames `F` (see the module's Frame type). Declare one
/// per controller as a `static`, give it to [`Can::new`], and call
/// [`on_interrupt`](Self::on_interrupt) from the controller's interrupt
/// handler.
pub struct State<C: Clock, const N: usize, F: ChannelFrame = Frame> {
    inner: Mutex<RefCell<Inner<C::Instant, N, F>>>,
}

struct Inner<T, const N: usize, F> {
    can: Option<Driver>,
    shared: Shared<F, T, N, SLOTS>,
    capacity: usize,
    /// Whether to start recovery on going bus-off ([`Options::auto_recover`]).
    auto_recover: bool,
    /// Who waits for an event ([`AsyncReceiveEvents::wait_event`]).
    waker: Option<Waker>,
}

impl<C: Clock, const N: usize, F: ChannelFrame> State<C, N, F> {
    /// A state with no controller yet.
    ///
    /// # Panics
    ///
    /// When `N` is 8 or less, too few for the transmission reports: at compile
    /// time when the state is a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            inner: Mutex::new(RefCell::new(Inner {
                can: None,
                shared: Shared::new(),
                capacity: 0,
                auto_recover: false,
                waker: None,
            })),
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut Inner<C::Instant, N, F>) -> R) -> R {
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

impl<C: Clock, const N: usize, F: ChannelFrame> Default for State<C, N, F> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Clone, const N: usize, F: ChannelFrame> Inner<T, N, F> {
    /// Takes in whatever has happened, stamping it `now`.
    fn handle(&mut self, now: &T) {
        let Some(can) = self.can.as_mut() else { return };
        let shared = &mut self.shared;
        // Cleared first, so that what happens from here on interrupts again.
        let pending = can.interrupts();
        can.clear_interrupts(pending);
        if pending.contains(CanFdInterrupt::DataOverrun) {
            shared.overrun();
            can.clear_rx_overrun();
        }
        if pending.contains(CanFdInterrupt::BusError) {
            shared.bus_error(bus_error_kind(can.error_capture().kind));
        }
        if pending.contains(CanFdInterrupt::ArbitrationLost) {
            shared.arbitration_lost = shared.arbitration_lost.wrapping_add(1);
        }
        finish(can, shared, now);
        while can.rx_frame_count() > 0 {
            match can.receive() {
                // An FD frame, on a channel of classic frames, is dropped.
                Ok(frame) => match decode(&frame).and_then(|frame| F::try_from(frame).ok()) {
                    Some(frame) => shared.received(frame, now.clone()),
                    None => shared.dropped(),
                },
                Err(_) => break,
            }
        }
        let state = bus_state(can.error_state(), can.error_warning());
        if self.auto_recover {
            start_recovery(can, shared, state);
        }
        shared.set_bus_state(state);
    }
}

/// Asks the controller, bus-off by `state`, to rejoin, unless it was asked to
/// already and is still rejoining.
fn start_recovery<F, T, const N: usize>(can: &mut Driver, shared: &mut Shared<F, T, N, SLOTS>, state: BusState) {
    if state == BusState::BusOff && !shared.recovering {
        can.request_bus_off_recovery();
        shared.recovering = true;
    }
}

/// The kind of bus error esp-hal's capture gives.
const fn bus_error_kind(kind: hal::BusErrorKind) -> BusErrorKind {
    match kind {
        hal::BusErrorKind::Bit => BusErrorKind::Bit,
        hal::BusErrorKind::Crc => BusErrorKind::Crc,
        hal::BusErrorKind::Form => BusErrorKind::Form,
        hal::BusErrorKind::Ack => BusErrorKind::Acknowledgement,
        hal::BusErrorKind::Stuff => BusErrorKind::Stuff,
        hal::BusErrorKind::Unknown(_) => BusErrorKind::Other,
    }
}

/// Takes in the transmissions that have finished, freeing their buffers,
/// queues the reports now due, and raises the priorities of those left.
fn finish<F, T: Clone, const N: usize>(can: &mut Driver, shared: &mut Shared<F, T, N, SLOTS>, now: &T) {
    let mut finished = [(0, false); SLOTS];
    let mut count = 0;
    for slot in shared.outstanding.unfinished() {
        match can.tx_buffer_state(slot) {
            TxBufferState::Ok => {
                finished[count] = (slot, true);
                count += 1;
            }
            TxBufferState::Failed | TxBufferState::Aborted => {
                finished[count] = (slot, false);
                count += 1;
            }
            _ => {}
        }
    }
    // Not sent: aborted if that was asked for, else the controller gave up,
    // which with no retransmission limit is on going bus-off.
    let cause = if matches!(can.error_state(), ErrorState::BusOff) { Cause::BusOff } else { Cause::Unknown };
    for &(slot, sent) in &finished[..count] {
        let _ = if sent { shared.outstanding.finish(slot, Some(now.clone())) } else { shared.outstanding.give_up(slot, cause) };
        can.release_tx_buffer(slot);
    }
    shared.report();
    prioritise(can, shared);
}

/// Gives the unfinished transmissions priorities in the order they were
/// handed over, the oldest the highest, raising them oldest first.
fn prioritise<F, T, const N: usize>(can: &mut Driver, shared: &mut Shared<F, T, N, SLOTS>) {
    for (rank, slot) in shared.outstanding.unfinished().enumerate() {
        can.set_tx_priority(slot, priority(rank));
    }
}

/// The priority of the unfinished transmission `rank` places after the
/// oldest.
fn priority(rank: usize) -> u8 {
    MAX_TX_PRIORITY.saturating_sub(u8::try_from(rank).unwrap_or(u8::MAX))
}

/// The bus state an error state stands for, with an error counter at the
/// warning level or not.
const fn bus_state(state: ErrorState, warning: bool) -> BusState {
    match state {
        ErrorState::Active if warning => BusState::ErrorWarning,
        ErrorState::Active => BusState::ErrorActive,
        ErrorState::Passive => BusState::ErrorPassive,
        ErrorState::BusOff => BusState::BusOff,
    }
}

/// The frame to send for `frame`. A classic frame's DLC of 9 to 15 goes as 8:
/// esp-hal's frames take their DLC from their length.
fn encode(frame: &Frame) -> Option<hal::Frame> {
    let id: Id = match frame.id() {
        CanId::Standard(id) => StandardId::new(id)?.into(),
        CanId::Extended(id) => ExtendedId::new(id)?.into(),
    };
    match frame {
        Frame::Can(can) if can.is_remote_frame() => hal::Frame::new_request(id, can.dlc().min(8)),
        Frame::Can(can) => hal::Frame::new(id, can.data()),
        Frame::Fd(fd) => hal::Frame::new_fd(id, fd.data()).map(|frame| frame.with_bit_rate_switch(fd.brs())),
    }
    .ok()
}

/// The can-hal frame for a frame received.
fn decode(frame: &hal::Frame) -> Option<Frame> {
    let id = match frame.id() {
        Id::Standard(id) => CanId::Standard(id.as_raw()),
        Id::Extended(id) => CanId::Extended(id.as_raw()),
    };
    if frame.is_fd() {
        CanFdFrame::new(id, frame.payload(), frame.is_bit_rate_switched(), frame.error_state_indicator()).map(Frame::Fd)
    } else if frame.is_request() {
        CanFrame::new_remote(id, frame.requested_len()).map(Frame::Can)
    } else {
        CanFrame::new(id, frame.payload()).map(Frame::Can)
    }
}

/// A CAN FD channel with confirmed transmission, of frames `F`
/// ([`ChannelFrame`]), as its [`State`] holds them.
pub struct Can<C: Clock + 'static, const N: usize, F: ChannelFrame = Frame> {
    state: &'static State<C, N, F>,
}

impl<C: Clock, const N: usize, F: ChannelFrame> Can<C, N, F> {
    /// Starts the controller and binds it to `state`, with `handler` (which
    /// calls [`State::on_interrupt`]) as its interrupt handler. Frames go on
    /// the bus in the order they are handed over, each retransmitted until it
    /// is sent, whatever retransmission limit `can` was configured with (see
    /// the module's Retransmission).
    ///
    /// # Errors
    ///
    /// [`Error::StateInUse`] if `state` already serves a channel,
    /// [`Error::Config`] if the driver refuses the unlimited retransmission,
    /// and [`Error::Driver`] if the controller doesn't join the bus.
    pub fn new(mut can: Driver, state: &'static State<C, N, F>, handler: InterruptHandler, options: Options) -> Result<Self, Error> {
        if state.with(|inner| inner.can.is_some()) {
            return Err(Error::StateInUse);
        }
        let config = can.config().with_retransmit_limit_none();
        can.apply_config(&config).map_err(Error::Config)?;
        can.set_interrupt_handler(handler);
        can.start().map_err(Error::Driver)?;
        let capacity = usize::from(can.tx_buffer_count()).min(SLOTS);
        let now = C::now();
        state.with(|inner| {
            can.clear_interrupts(enumset::EnumSet::all());
            can.listen(interrupts());
            inner.can = Some(can);
            inner.capacity = capacity;
            inner.shared.report_bus_errors = options.bus_errors;
            inner.auto_recover = options.auto_recover;
            // Frames received before the interrupts were on raise none.
            inner.handle(&now);
        });
        Ok(Self { state })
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
            let mut can = inner.can.take().expect("the channel holds the driver");
            can.unlisten(enumset::EnumSet::all());
            inner.shared = Shared::new();
            can
        })
    }

    /// Asks the bus-off controller to rejoin, and returns without waiting for
    /// it to: it rejoins after 128 runs of 11 recessive bits, reported as a
    /// change of bus state. Does nothing if it isn't bus-off, or if it was
    /// asked to already and is still rejoining (as it is at once with
    /// [`Options::auto_recover`]).
    pub fn recover(&mut self) {
        self.with(|can, shared, _| {
            let state = shared.bus_state;
            start_recovery(can, shared, state);
        });
    }

    fn with<R>(&self, f: impl FnOnce(&mut Driver, &mut Shared<F, C::Instant, N, SLOTS>, usize) -> R) -> R {
        self.state.with(|inner| {
            let capacity = inner.capacity;
            let can = inner.can.as_mut().expect("the channel holds the driver");
            f(can, &mut inner.shared, capacity)
        })
    }

    /// How many transmissions can be outstanding at once:
    /// [`ConfirmedTransmit::capacity`] for either frame type.
    fn room(&self) -> usize {
        self.state.with(|inner| inner.capacity)
    }

    /// Hands `frame` to the controller: [`ConfirmedTransmit::try_transmit`]
    /// for either frame type.
    fn transmit(&mut self, frame: &Frame) -> Result<TransmitId, TryTransmitError<Error>> {
        let frame = encode(frame).ok_or(TryTransmitError::Backend(Error::InvalidFrame))?;
        let now = C::now();
        self.with(|can, shared, capacity| {
            // Take in what has finished, so that its buffer is free and its
            // report queued.
            finish(can, shared, &now);
            if !shared.has_room(capacity) {
                return Err(TryTransmitError::Full);
            }
            // Below every transmission unfinished, before it's armed: the
            // buffer esp-hal's driver will choose is the first free one.
            let rank = shared.outstanding.unfinished().count();
            if let Some(slot) = (0..can.tx_buffer_count()).find(|&slot| can.tx_buffer_state(slot).is_writable()) {
                can.set_tx_priority(slot, priority(rank));
            }
            let slot = can.transmit(&frame).map_err(|error| match error {
                hal::Error::NoFreeTxBuffer => TryTransmitError::Full,
                error => TryTransmitError::Backend(Error::Driver(error)),
            })?;
            // Again, in case the driver chose another: it's still waiting.
            can.set_tx_priority(slot, priority(rank));
            let id = shared.take_id();
            shared.outstanding.push(id, slot);
            Ok(id)
        })
    }

    /// Asks the controller to withdraw transmission `id`:
    /// [`ConfirmedTransmit::abort`] for either frame type.
    fn cancel(&mut self, id: TransmitId) {
        self.with(|can, shared, _| {
            if let Some(slot) = shared.outstanding.request_abort(id) {
                can.abort_transmit(slot);
            }
        });
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> ConfirmedTransmit<F> for Can<C, N, F> {
    type Error = Error;

    fn capacity(&self) -> usize {
        self.room()
    }

    fn try_transmit(&mut self, frame: &F) -> Result<TransmitId, TryTransmitError<Error>> {
        self.transmit(&frame.clone().into())
    }

    fn abort(&mut self, id: TransmitId) -> Result<(), AbortError<Error>> {
        self.cancel(id);
        Ok(())
    }
}

/// A channel of [`Frame`]s sends classic frames too.
impl<C: Clock, const N: usize> ConfirmedTransmit<CanFrame> for Can<C, N, Frame> {
    type Error = Error;

    fn capacity(&self) -> usize {
        self.room()
    }

    fn try_transmit(&mut self, frame: &CanFrame) -> Result<TransmitId, TryTransmitError<Error>> {
        self.transmit(&Frame::Can(frame.clone()))
    }

    fn abort(&mut self, id: TransmitId) -> Result<(), AbortError<Error>> {
        self.cancel(id);
        Ok(())
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> ReceiveEvents<F> for Can<C, N, F> {
    type Error = Error;
    type Timestamp = C::Instant;

    fn receive_event(&mut self) -> Result<Event<F, C::Instant>, Error> {
        loop {
            if let Some(event) = self.try_receive_event()? {
                return Ok(event);
            }
            core::hint::spin_loop();
        }
    }

    fn try_receive_event(&mut self) -> Result<Option<Event<F, C::Instant>>, Error> {
        Ok(self.with(|_, shared, _| shared.events.pop()))
    }

    fn receive_event_timeout(&mut self, timeout: Duration) -> Result<Option<Event<F, C::Instant>>, Error> {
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

impl<C: Clock, const N: usize, F: ChannelFrame> AsyncReceiveEvents<F> for Can<C, N, F> {
    /// The interrupt handler wakes the wait once it has queued an event.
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

/// Live acceptance filtering on the core's three mask filters, exact or not
/// at all: each [`Filter`] becomes one mask filter, for classic and FD frames
/// alike, and a fourth is [`Error::TooManyFilters`], never a merge into
/// something broader. A frame passes if it matches any filter, so with
/// filters of one identifier kind only, frames of the other are rejected.
/// The range filter is left off.
///
/// The filters change while the channel stays on the bus, one at a time:
/// frames arriving meanwhile meet a mix of the old and the new.
impl<C: Clock, const N: usize, F: ChannelFrame> Filterable for Can<C, N, F> {
    type Error = Error;

    fn set_filters(&mut self, filters: &[Filter]) -> Result<(), Error> {
        const MASKS: [MaskFilter; 3] = [MaskFilter::A, MaskFilter::B, MaskFilter::C];
        self.with(|can, _, _| {
            if filters.is_empty() {
                can.accept_all();
                return Ok(());
            }
            if filters.len() > MASKS.len() {
                can.accept_all();
                return Err(Error::TooManyFilters);
            }
            can.disable_range_filter();
            for (index, mask) in MASKS.into_iter().enumerate() {
                match filters.get(index).map(mask_config) {
                    Some(config) => can.set_mask_filter(mask, &config),
                    None => can.disable_mask_filter(mask),
                }
            }
            Ok(())
        })
    }

    fn clear_filters(&mut self) -> Result<(), Error> {
        self.with(|can, _, _| can.accept_all());
        Ok(())
    }
}

/// The mask filter for a can-hal filter, whose mask and id are in range.
fn mask_config(filter: &Filter) -> MaskFilterConfig {
    match filter.id {
        CanId::Standard(id) => {
            #[expect(clippy::cast_possible_truncation, reason = "Filter::new keeps a standard mask to 11 bits")]
            let mask = filter.mask as u16;
            MaskFilterConfig::standard(StandardId::new(id & 0x7FF).unwrap_or(StandardId::ZERO), StandardId::new(mask & 0x7FF).unwrap_or(StandardId::ZERO))
        }
        CanId::Extended(id) => MaskFilterConfig::extended(ExtendedId::new(id & 0x1FFF_FFFF).unwrap_or(ExtendedId::ZERO), ExtendedId::new(filter.mask & 0x1FFF_FFFF).unwrap_or(ExtendedId::ZERO)),
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> BusStatus for Can<C, N, F> {
    type Error = Error;

    fn bus_state(&self) -> Result<BusState, Error> {
        Ok(self.state.with(|inner| inner.can.as_ref().map_or(BusState::ErrorActive, |can| bus_state(can.error_state(), can.error_warning()))))
    }

    fn error_counters(&self) -> Result<ErrorCounters, Error> {
        Ok(self.state.with(|inner| {
            inner.can.as_ref().map_or(ErrorCounters { transmit: 0, receive: 0 }, |can| ErrorCounters {
                transmit: u8::try_from(can.transmit_error_count()).unwrap_or(u8::MAX),
                receive: u8::try_from(can.receive_error_count()).unwrap_or(u8::MAX),
            })
        }))
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> Recover for Can<C, N, F> {
    type Error = Error;

    /// As [`Can::recover`].
    fn recover(&mut self) -> Result<(), Error> {
        Can::recover(self);
        Ok(())
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> Statistics for Can<C, N, F> {
    type Error = Error;

    fn statistics(&self) -> Result<BusStatistics, Error> {
        Ok(self.state.with(|inner| inner.shared.statistics()))
    }
}
