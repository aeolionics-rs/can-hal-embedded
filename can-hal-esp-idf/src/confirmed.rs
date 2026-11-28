// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The controller as a confirmed channel of `can-hal`'s: frames handed over only when there is room
//! for them, each reported once its transmission ends, in the order they were handed over, among
//! the frames received and the changes of error state ([`can_hal::ReceiveEvents`]).
//!
//! The driver sends what it is given in order, from one queue, so frames go in the order handed
//! over. How it maps onto the traits:
//!
//! - **Room** is a transmit slot: up to [`TX_SLOTS`] at once, or fewer by the channel's capacity.
//!   With a capacity of 1 a frame is handed over only when the last one's report is in.
//! - **A failed transmission** (the driver gives up on one now and then under load, though the
//!   controller should retry by itself) is sent again from its slot if no frame was handed over
//!   after it, which keeps the order; otherwise it is reported [`Failure::GaveUp`].
//! - **An abort** withdraws the oldest frame outstanding, the one in the controller's buffer, if
//!   its transmission hasn't started; frames queued behind it can't be taken back, so a sender
//!   that must be able to withdraw any of its frames hands them over one at a time. On the
//!   ESP32-S3 the controller reports an aborted frame as transmitted whether or not it went, so it
//!   is reported [`Abort::Unconfirmed`]; the FD controller says, so there it is
//!   [`Abort::Confirmed`], or [`Outcome::Sent`] if it went.
//! - **A report lost** to a full receive queue: once a frame has gone unreported for the channel's
//!   report limit, and the driver has finished with every frame, those outstanding are reported
//!   [`Failure::Unconfirmed`]. A frame nobody acknowledges is retransmitted until somebody does,
//!   and waits as long.
//! - **The error state** is reported as [`Event::BusStateChanged`] when it changes, in its place
//!   among the frames as near as the driver says: its warning level is error-active still.
//! - **Its frames** are can-hal's: [`CanFrame`] for a classic bus, data and remote frames, each
//!   with its DLC; or [`can_hal::Frame`] on a controller that has CAN FD (the ESP32-S31's), classic
//!   or FD. A frame the channel's type can't carry (an FD frame, to a `CanFrame` channel) is passed
//!   over. FD frames go at the nominal bitrate: the controller is started without a data-phase
//!   timing, and the driver refuses a frame with the bit rate switch set.

use std::collections::VecDeque;
use std::marker::PhantomData;
use std::sync::Arc;
use std::time::{Duration, Instant};

use can_hal::{Abort, AbortError, BusState, BusStatistics, BusStatus, CanFrame, ConfirmedTransmit, ErrorCounters, Event, Failure, Outcome, ReceiveEvents, Recover, Statistics, Timestamped, TransmitId, TryTransmitError};
use esp_idf_svc::sys::{ESP_ERR_INVALID_STATE, ESP_ERR_TIMEOUT, EspError};

use crate::driver::Taken;
use crate::{Frame, Received, State, TX_SLOTS, Twai};

mod sealed {
    pub trait Sealed {}
    impl Sealed for can_hal::CanFrame {}
    impl Sealed for can_hal::Frame {}
}

/// A frame a [`ConfirmedChannel`] takes and gives: can-hal's [`CanFrame`], classic, or its
/// [`can_hal::Frame`], classic or FD. This crate's to say which: it is sealed.
pub trait ChannelFrame: sealed::Sealed + Sized {
    /// The frame as the controller sends it.
    #[doc(hidden)]
    fn to_twai(&self) -> Frame;
    /// A frame the controller heard, if this type carries it.
    #[doc(hidden)]
    fn from_twai(frame: &Frame) -> Option<Self>;
}

impl ChannelFrame for CanFrame {
    fn to_twai(&self) -> Frame {
        Frame::from(self)
    }

    /// Data and remote frames; an FD frame is passed over.
    fn from_twai(frame: &Frame) -> Option<Self> {
        CanFrame::try_from(frame).ok()
    }
}

impl ChannelFrame for can_hal::Frame {
    fn to_twai(&self) -> Frame {
        Frame::from(self)
    }

    fn from_twai(frame: &Frame) -> Option<Self> {
        can_hal::Frame::try_from(frame).ok()
    }
}

/// How long a frame may go unreported before the channel gives up on its report, unless set
/// otherwise ([`ConfirmedChannel::with_report_limit`]): at 250 kbit/s a frame takes about half a
/// millisecond, so this is long past any frame that went.
pub const REPORT_LIMIT: Duration = Duration::from_secs(1);
/// The longest a blocking receive sleeps on the queue before it looks at the frames outstanding.
const LOOK_EVERY: Duration = Duration::from_millis(100);

/// A frame handed over and not yet reported: its id, its transmit slot, when it was handed over,
/// and whether its sender has asked for it back.
struct Outstanding {
    id: TransmitId,
    slot: usize,
    since: Instant,
    withdrawn: bool,
}

/// What one look at the controller found.
enum Polled<F> {
    Event(Event<F, Duration>),
    /// Another thread woke the reader ([`Twai::wake`]).
    Woken,
    /// Nothing, for now.
    Empty,
}

/// The controller as a confirmed channel of can-hal's frames `F` ([`ConfirmedTransmit`] and
/// [`ReceiveEvents`] for `F`): classic [`CanFrame`]s unless said otherwise, or [`can_hal::Frame`]s,
/// classic or FD, on a controller that has CAN FD. With [`Recover`], [`BusStatus`] and
/// [`Statistics`]. Its timestamps are times on the chip's monotonic clock, since boot. For the one
/// thread that sees to the bus, which reads all that the controller has: the controller's own
/// [`recv`](Twai::recv) is not for use beside it.
pub struct ConfirmedChannel<F: ChannelFrame = CanFrame> {
    twai: Arc<Twai>,
    capacity: usize,
    next_id: u32,
    /// Oldest first.
    outstanding: VecDeque<Outstanding>,
    /// Reports owed, of frames given up on together, to come before anything else.
    owed: VecDeque<(TransmitId, Outcome<Duration>)>,
    /// The error state last reported.
    state: BusState,
    report_limit: Duration,
    frames: PhantomData<fn(F) -> F>,
}

impl ConfirmedChannel<CanFrame> {
    /// `twai` as a confirmed channel of classic frames, with room for `capacity` frames at once.
    /// It allocates nothing after this.
    ///
    /// # Panics
    ///
    /// If `capacity` is 0, or over [`TX_SLOTS`].
    #[must_use]
    pub fn new(twai: Arc<Twai>, capacity: usize) -> Self {
        Self::of(twai, capacity)
    }
}

impl ConfirmedChannel<can_hal::Frame> {
    /// `twai` as a confirmed channel of classic and FD frames, for a controller that has CAN FD
    /// (the ESP32-S31's), with room for `capacity` frames at once. It allocates nothing after
    /// this.
    ///
    /// # Panics
    ///
    /// If `capacity` is 0, or over [`TX_SLOTS`].
    #[must_use]
    pub fn new_fd(twai: Arc<Twai>, capacity: usize) -> Self {
        Self::of(twai, capacity)
    }
}

impl<F: ChannelFrame> ConfirmedChannel<F> {
    fn of(twai: Arc<Twai>, capacity: usize) -> Self {
        assert!((1..=TX_SLOTS).contains(&capacity), "a capacity of 1 to {TX_SLOTS} frames, not {capacity}");
        ConfirmedChannel {
            twai,
            capacity,
            next_id: 0,
            outstanding: VecDeque::with_capacity(capacity),
            owed: VecDeque::with_capacity(capacity),
            state: BusState::ErrorActive,
            report_limit: REPORT_LIMIT,
            frames: PhantomData,
        }
    }

    /// The channel, giving up on a frame's report after `limit` rather than [`REPORT_LIMIT`].
    #[must_use]
    pub fn with_report_limit(mut self, limit: Duration) -> Self {
        self.report_limit = limit;
        self
    }

    /// The controller itself: to start, stop and wake it.
    #[must_use]
    pub fn twai(&self) -> &Twai {
        &self.twai
    }

    /// The next event, if there is one now.
    fn poll(&mut self) -> Polled<F> {
        loop {
            if let Some((id, outcome)) = self.owed.pop_front() {
                return Polled::Event(Event::Transmitted { id, outcome });
            }
            let received = match self.twai.take() {
                Some(Taken::Received(received)) => received,
                // A wake comes when the error state changes, as well as from another thread.
                Some(Taken::Woken) => return self.state_changed().map_or(Polled::Woken, Polled::Event),
                None => {
                    if let Some(event) = self.state_changed() {
                        return Polled::Event(event);
                    }
                    self.give_up_if_lost();
                    if self.owed.is_empty() {
                        return Polled::Empty;
                    }
                    continue;
                }
            };
            let event = match received {
                Received::Frame { frame, at_us } => F::from_twai(&frame).map(|frame| Event::Received(Timestamped::new(frame, Duration::from_micros(at_us)))),
                Received::TxDone { at_us, ok, slot } => self.done(slot, ok, at_us),
            };
            if let Some(event) = event {
                return Polled::Event(event);
            }
        }
    }

    /// The error state, if it is other than last reported.
    fn state_changed(&mut self) -> Option<Event<F, Duration>> {
        let state = bus_state(self.twai.state_change()?);
        (state != self.state).then(|| {
            self.state = state;
            Event::BusStateChanged(state)
        })
    }

    /// The controller finished the transmission from `slot`: its report, or none if it goes again
    /// (or the slot's frame was already given up on).
    fn done(&mut self, slot: usize, ok: bool, at_us: u64) -> Option<Event<F, Duration>> {
        let index = self.outstanding.iter().position(|outstanding| outstanding.slot == slot)?;
        if index != 0 {
            log::warn!("the controller finished a frame before one handed over ahead of it");
        }
        let outcome = if self.outstanding[index].withdrawn {
            if ok {
                aborted_but_finished(Duration::from_micros(at_us))
            } else {
                self.twai.release(slot);
                Outcome::Aborted(Abort::Confirmed)
            }
        } else if ok {
            Outcome::Sent(Duration::from_micros(at_us))
        } else if self.outstanding.len() == 1 && self.twai.retry(slot).is_ok() {
            // Nothing behind it to overtake: it goes again, from the same slot.
            self.outstanding[index].since = Instant::now();
            return None;
        } else {
            self.twai.release(slot);
            Outcome::Failed(Failure::GaveUp)
        };
        let outstanding = self.outstanding.remove(index)?;
        Some(Event::Transmitted { id: outstanding.id, outcome })
    }

    /// Gives up on the frames outstanding, owing their reports, if the oldest has gone unreported
    /// for the report limit and the driver has finished with them all, or is stopped.
    fn give_up_if_lost(&mut self) {
        let Some(oldest) = self.outstanding.front() else { return };
        if oldest.since.elapsed() <= self.report_limit {
            return;
        }
        // Still sending (nobody acknowledging, say): the frames may yet be reported.
        if !self.twai.reclaim() && self.twai.is_running() {
            return;
        }
        for outstanding in self.outstanding.drain(..) {
            self.owed.push_back((outstanding.id, Outcome::Failed(Failure::Unconfirmed)));
        }
    }
}

/// What became of a withdrawn frame the controller says it finished with success.
#[cfg(not(esp_idf_soc_twai_fd_supported))]
fn aborted_but_finished(_at: Duration) -> Outcome<Duration> {
    // The ESP32-S3's controller sets its transmission-complete bit on an abort whether or not the
    // frame went, and the driver takes success from that bit.
    Outcome::Aborted(Abort::Unconfirmed)
}

/// What became of a withdrawn frame the controller says it finished with success.
#[cfg(esp_idf_soc_twai_fd_supported)]
fn aborted_but_finished(at: Duration) -> Outcome<Duration> {
    // The FD controller reports an aborted frame that didn't go as failed: this one went.
    Outcome::Sent(at)
}

fn bus_state(state: State) -> BusState {
    match state {
        State::Active | State::Warning => BusState::ErrorActive,
        State::Passive => BusState::ErrorPassive,
        State::BusOff => BusState::BusOff,
    }
}

fn stopped() -> EspError {
    EspError::from_infallible::<ESP_ERR_INVALID_STATE>()
}

impl<F: ChannelFrame> ConfirmedTransmit<F> for ConfirmedChannel<F> {
    type Error = EspError;

    fn capacity(&self) -> usize {
        self.capacity
    }

    /// # Errors
    ///
    /// [`TryTransmitError::Full`] with no room; otherwise the driver's, as it can't take the frame:
    /// `ESP_ERR_INVALID_STATE` if the controller is stopped, or bus-off, say; `ESP_ERR_INVALID_ARG`
    /// for an FD frame with the bit rate switch set, or on a controller without CAN FD.
    fn try_transmit(&mut self, frame: &F) -> Result<TransmitId, TryTransmitError<EspError>> {
        if self.outstanding.len() + self.owed.len() >= self.capacity {
            return Err(TryTransmitError::Full);
        }
        let slot = (0..self.capacity).find(|slot| self.outstanding.iter().all(|outstanding| outstanding.slot != *slot)).ok_or(TryTransmitError::Full)?;
        match self.twai.send(&frame.to_twai(), slot) {
            Ok(()) => {}
            // The driver hasn't finished with the slot, though its frame was reported.
            Err(e) if e.code() == ESP_ERR_TIMEOUT => return Err(TryTransmitError::Full),
            Err(e) => return Err(TryTransmitError::Backend(e)),
        }
        let id = TransmitId(self.next_id);
        self.next_id = self.next_id.wrapping_add(1);
        self.outstanding.push_back(Outstanding {
            id,
            slot,
            since: Instant::now(),
            withdrawn: false,
        });
        Ok(id)
    }

    /// Withdraws transmission `id` if it is the oldest outstanding, the one the controller has, and
    /// hasn't started. Others are accepted, but go: the driver can't take back what it has queued.
    fn abort(&mut self, id: TransmitId) -> Result<(), AbortError<EspError>> {
        if let Some(oldest) = self.outstanding.front_mut()
            && oldest.id == id
            && !oldest.withdrawn
        {
            oldest.withdrawn = true;
            self.twai.abort();
        }
        Ok(())
    }
}

impl<F: ChannelFrame> ReceiveEvents<F> for ConfirmedChannel<F> {
    type Error = EspError;
    type Timestamp = Duration;

    /// Waits for the next event. A [`wake`](Twai::wake) doesn't end the wait.
    fn receive_event(&mut self) -> Result<Event<F, Duration>, EspError> {
        loop {
            match self.poll() {
                Polled::Event(event) => return Ok(event),
                Polled::Woken | Polled::Empty => {
                    let _ = self.twai.wait(LOOK_EVERY);
                }
            }
        }
    }

    fn try_receive_event(&mut self) -> Result<Option<Event<F, Duration>>, EspError> {
        loop {
            match self.poll() {
                Polled::Event(event) => return Ok(Some(event)),
                Polled::Woken => {}
                Polled::Empty => return Ok(None),
            }
        }
    }

    /// Waits up to `timeout` for the next event; `None` when it runs out, or early when another
    /// thread [wakes](Twai::wake) the reader.
    fn receive_event_timeout(&mut self, timeout: Duration) -> Result<Option<Event<F, Duration>>, EspError> {
        let until = Instant::now() + timeout;
        loop {
            match self.poll() {
                Polled::Event(event) => return Ok(Some(event)),
                Polled::Woken => return Ok(None),
                Polled::Empty => {
                    let left = until.saturating_duration_since(Instant::now());
                    if left.is_zero() {
                        return Ok(None);
                    }
                    let _ = self.twai.wait(left.min(LOOK_EVERY));
                }
            }
        }
    }
}

impl<F: ChannelFrame> Recover for ConfirmedChannel<F> {
    type Error = EspError;

    /// # Errors
    ///
    /// `ESP_ERR_INVALID_STATE` if the controller is stopped; else the driver's, as it isn't
    /// bus-off.
    fn recover(&mut self) -> Result<(), EspError> {
        self.twai.recover()
    }
}

impl<F: ChannelFrame> BusStatus for ConfirmedChannel<F> {
    type Error = EspError;

    /// # Errors
    ///
    /// `ESP_ERR_INVALID_STATE` if the controller is stopped, or the driver can't say.
    fn bus_state(&self) -> Result<BusState, EspError> {
        self.twai.status().state.map(bus_state).ok_or_else(stopped)
    }

    /// # Errors
    ///
    /// `ESP_ERR_INVALID_STATE` if the controller is stopped, or the driver can't say.
    fn error_counters(&self) -> Result<ErrorCounters, EspError> {
        let (transmit, receive) = self.twai.status().error_counters.ok_or_else(stopped)?;
        let saturate = |count: u32| u8::try_from(count).unwrap_or(u8::MAX);
        Ok(ErrorCounters {
            transmit: saturate(transmit),
            receive: saturate(receive),
        })
    }
}

impl<F: ChannelFrame> Statistics for ConfirmedChannel<F> {
    type Error = EspError;

    /// Never fails: the counts are kept whether or not the controller is started.
    fn statistics(&self) -> Result<BusStatistics, EspError> {
        let status = self.twai.status();
        let mut statistics = BusStatistics::default();
        statistics.rx_frames = Some(status.rx_frames);
        statistics.tx_frames = Some(status.tx_sent);
        statistics.rx_dropped = Some(status.dropped);
        statistics.rx_overruns = Some(status.overruns);
        statistics.arbitration_lost = Some(status.arbitration_lost);
        statistics.bus_errors = status.bus_errors;
        statistics.tx_failed = Some(status.tx_failed);
        Ok(statistics)
    }
}
