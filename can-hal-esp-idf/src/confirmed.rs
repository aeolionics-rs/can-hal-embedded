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
//!   ESP32-S3 the controller reports an aborted frame as transmitted whether or not it went: it is
//!   reported [`Abort::Confirmed`] if the controller was seen to withdraw it before it started
//!   (it alone outstanding), and otherwise [`Abort::Unconfirmed`], as it may have gone. The FD
//!   controller says, so there it is [`Abort::Confirmed`], or [`Outcome::Sent`] if it went.
//! - **Room for every report:** the receive queue keeps room for the report of every frame
//!   outstanding, so none is lost: a frame received is dropped and counted rather than take it,
//!   and a frame is refused ([`TryTransmitError::Full`]) rather than handed over without it. A
//!   frame nobody acknowledges is retransmitted until somebody does, and is reported then.
//! - **Going bus-off** fails the frames the controller has ([`Failure::BusOff`], or, withdrawn,
//!   [`Abort::Confirmed`]: they didn't go), after the change of state, and frees their room; the
//!   frames queued behind them stay, and go after [recovery](Recover). On the ESP32-S3 that is the
//!   frame in its buffer, which the driver says nothing of: this crate does
//!   ([`Received::Cancelled`](crate::Received::Cancelled)).
//! - **A stop** ([`Twai::stop`], or a restart) abandons the frames the controller has: each is
//!   reported [`Failure::Unconfirmed`] (or, withdrawn, [`Abort::Unconfirmed`]), as it may have gone.
//! - **The error state** is reported as [`Event::BusStateChanged`] when it changes, in its place
//!   among the frames as near as the driver says. The driver's warning state is error active
//!   still, and is reported as [`Event::ErrorWarning`]: set in it, error passive and bus-off.
//! - **Bus errors**, when the controller's [`Config::bus_errors`](crate::driver::Config) asks,
//!   are reported as [`Event::BusError`], the driver telling bit, form, stuff and acknowledgement
//!   errors apart. [`Statistics`] counts them whether reported or not, with those the driver flags
//!   as none of these (a CRC error among them), which aren't reported; and lost arbitration apart.
//! - **Its frames** are can-hal's: [`CanFrame`] for a classic bus, data and remote frames, each
//!   with its DLC; or [`can_hal::Frame`] on a controller that has CAN FD (the ESP32-S31's), classic
//!   or FD. A frame the channel's type can't carry (an FD frame, to a `CanFrame` channel) is passed
//!   over, and counted received and dropped ([`Statistics`]). FD frames go at the nominal bitrate: the controller is started without a data-phase
//!   timing, and the driver refuses a frame with the bit rate switch set.

use std::collections::VecDeque;
use std::future::{Future, poll_fn};
use std::marker::PhantomData;
use std::sync::Arc;
use std::task::Poll;
use std::time::{Duration, Instant};

use can_hal::{Abort, AbortError, AsyncReceiveEvents, BusState, BusStatistics, BusStatus, CanFrame, ConfirmedTransmit, ErrorCounters, Event, Failure, Outcome, ReceiveEvents, Recover, Statistics, Timestamped, TransmitId, TryTransmitError};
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

    /// Data and remote frames; an FD frame is passed over, and counted dropped.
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

/// The longest a blocking receive sleeps on the queue before it looks again, for a change of
/// error state whose marker found no room.
const LOOK_EVERY: Duration = Duration::from_millis(100);

/// A frame handed over and not yet reported: its id, its transmit slot, whether its sender has
/// asked for it back, and whether the controller was seen to withdraw it before it started
/// ([`Twai::abort`]).
struct Outstanding {
    id: TransmitId,
    slot: usize,
    withdrawn: bool,
    before_start: bool,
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
    /// The error state last reported, and the driver's last read: the warning level is its own.
    state: BusState,
    latest: State,
    /// Whether the warning level last reported was set.
    warning: bool,
    /// Frames the driver counted sent that were withdrawn before they started (an ESP32-S3's
    /// abort), left out of the statistics.
    aborted_counted_sent: u64,
    /// Frames received that `F` doesn't carry (an FD frame, on a channel of classic frames),
    /// counted dropped.
    passed_over: u64,
    /// The event a [`wait_event`](AsyncReceiveEvents::wait_event) found, which the next read
    /// returns: what the queue holds may turn out to be no event, so the wait takes it to see.
    ready: Option<Event<F, Duration>>,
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
            state: BusState::ErrorActive,
            latest: State::Active,
            warning: false,
            aborted_counted_sent: 0,
            passed_over: 0,
            ready: None,
            frames: PhantomData,
        }
    }

    /// The controller itself: to start, stop and wake it.
    #[must_use]
    pub fn twai(&self) -> &Twai {
        &self.twai
    }

    /// The next event, if there is one now. A marker only makes it look at the error state: a
    /// wake from another thread is left for the wait it is meant to end ([`Twai::take_wake`]).
    fn poll(&mut self) -> Option<Event<F, Duration>> {
        // The event a wait found.
        if let Some(event) = self.ready.take() {
            return Some(event);
        }
        // A change of warning level owed since a change of state was reported.
        if let Some(event) = self.warning_changed() {
            return Some(event);
        }
        loop {
            let received = match self.twai.take() {
                Some(Taken::Received(received)) => received,
                Some(Taken::Look) => match self.state_changed() {
                    Some(event) => return Some(event),
                    None => continue,
                },
                None => return self.state_changed(),
            };
            let event = match received {
                Received::Frame { frame, at_us } => {
                    let frame = F::from_twai(&frame);
                    if frame.is_none() {
                        self.passed_over = self.passed_over.wrapping_add(1);
                    }
                    frame.map(|frame| Event::Received(Timestamped::new(frame, Duration::from_micros(at_us))))
                }
                Received::TxDone { at_us, ok, slot } => self.done(slot, ok, at_us),
                Received::Abandoned { slot } => self.abandoned(slot),
                Received::Cancelled { slot } => self.cancelled(slot),
                Received::BusError(kind) => Some(Event::BusError(kind)),
            };
            if event.is_some() {
                return event;
            }
        }
    }

    /// The error state, if it is other than last reported, or else the warning level.
    fn state_changed(&mut self) -> Option<Event<F, Duration>> {
        if let Some(latest) = self.twai.state_change() {
            self.latest = latest;
        }
        let state = bus_state(self.latest);
        if state != self.state {
            self.state = state;
            return Some(Event::BusStateChanged(state));
        }
        self.warning_changed()
    }

    /// The warning level, if it is other than last reported: set in the driver's every state but
    /// error active.
    fn warning_changed(&mut self) -> Option<Event<F, Duration>> {
        let warning = self.latest != State::Active;
        (warning != self.warning).then(|| {
            self.warning = warning;
            Event::ErrorWarning(warning)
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
            if ok && self.outstanding[index].before_start {
                // An ESP32-S3's word of success for an abort that took.
                self.aborted_counted_sent += 1;
                Outcome::Aborted(Abort::Confirmed)
            } else if ok {
                aborted_but_finished(Duration::from_micros(at_us))
            } else {
                self.twai.release(slot);
                Outcome::Aborted(Abort::Confirmed)
            }
        } else if ok {
            Outcome::Sent(Duration::from_micros(at_us))
        } else if self.outstanding.len() == 1 && self.twai.retry(slot).is_ok() {
            // Nothing behind it to overtake: it goes again, from the same slot.
            return None;
        } else {
            self.twai.release(slot);
            Outcome::Failed(if self.latest == State::BusOff { Failure::BusOff } else { Failure::GaveUp })
        };
        let outstanding = self.outstanding.remove(index)?;
        Some(Event::Transmitted { id: outstanding.id, outcome })
    }

    /// The controller was stopped with the frame from `slot` unfinished: its report, as it may
    /// have gone (or none, if the slot's frame was already reported).
    fn abandoned(&mut self, slot: usize) -> Option<Event<F, Duration>> {
        let index = self.outstanding.iter().position(|outstanding| outstanding.slot == slot)?;
        let outstanding = self.outstanding.remove(index)?;
        let outcome = if outstanding.withdrawn { Outcome::Aborted(Abort::Unconfirmed) } else { Outcome::Failed(Failure::Unconfirmed) };
        Some(Event::Transmitted { id: outstanding.id, outcome })
    }

    /// The controller went bus-off with the frame from `slot` in its buffer, which didn't go: its
    /// report (or none, if the slot's frame was already reported).
    fn cancelled(&mut self, slot: usize) -> Option<Event<F, Duration>> {
        let index = self.outstanding.iter().position(|outstanding| outstanding.slot == slot)?;
        let outstanding = self.outstanding.remove(index)?;
        let outcome = if outstanding.withdrawn { Outcome::Aborted(Abort::Confirmed) } else { Outcome::Failed(Failure::BusOff) };
        Some(Event::Transmitted { id: outstanding.id, outcome })
    }
}

/// What became of a withdrawn frame the controller says it finished with success.
#[cfg(not(esp_idf_soc_twai_fd_supported))]
fn aborted_but_finished(_at: Duration) -> Outcome<Duration> {
    // The ESP32-S3's controller sets its transmission-complete bit on an abort whether or not the
    // frame went, and the driver takes success from that bit; this one wasn't seen withdrawn before
    // it started, so it may have gone.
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
    /// [`TryTransmitError::Full`] with no room: no slot free, or no room in the receive queue for
    /// its report besides the frames waiting there; otherwise the driver's, as it can't take the frame:
    /// `ESP_ERR_INVALID_STATE` if the controller is stopped, or bus-off, say; `ESP_ERR_INVALID_ARG`
    /// for an FD frame with the bit rate switch set, or on a controller without CAN FD.
    fn try_transmit(&mut self, frame: &F) -> Result<TransmitId, TryTransmitError<EspError>> {
        if self.outstanding.len() >= self.capacity {
            return Err(TryTransmitError::Full);
        }
        let slot = (0..self.capacity).find(|slot| self.outstanding.iter().all(|outstanding| outstanding.slot != *slot)).ok_or(TryTransmitError::Full)?;
        match self.twai.send(&frame.to_twai(), slot) {
            Ok(()) => {}
            // The driver hasn't finished with the slot, though its frame was reported, or the
            // receive queue has no room for the report.
            Err(e) if e.code() == ESP_ERR_TIMEOUT => return Err(TryTransmitError::Full),
            Err(e) => return Err(TryTransmitError::Backend(e)),
        }
        let id = TransmitId(self.next_id);
        self.next_id = self.next_id.wrapping_add(1);
        self.outstanding.push_back(Outstanding {
            id,
            slot,
            withdrawn: false,
            before_start: false,
        });
        Ok(id)
    }

    /// Withdraws transmission `id` if it is the oldest outstanding, the one the controller has, and
    /// hasn't started. Others are accepted, but go: the driver can't take back what it has queued.
    fn abort(&mut self, id: TransmitId) -> Result<(), AbortError<EspError>> {
        // With others behind it, the frame in the controller's buffer may be the next one.
        let alone = self.outstanding.len() == 1;
        if let Some(oldest) = self.outstanding.front_mut()
            && oldest.id == id
            && !oldest.withdrawn
        {
            oldest.withdrawn = true;
            oldest.before_start = self.twai.abort() && alone;
        }
        Ok(())
    }
}

impl<F: ChannelFrame> ReceiveEvents<F> for ConfirmedChannel<F> {
    type Error = EspError;
    type Timestamp = Duration;

    /// Waits for the next event. A [`wake`](Twai::wake) doesn't end the wait, and is kept for a
    /// [`receive_event_timeout`](Self::receive_event_timeout).
    fn receive_event(&mut self) -> Result<Event<F, Duration>, EspError> {
        loop {
            if let Some(event) = self.poll() {
                return Ok(event);
            }
            let _ = self.twai.wait(LOOK_EVERY);
        }
    }

    /// The next event, if there is one now. A [`wake`](Twai::wake) is kept for a
    /// [`receive_event_timeout`](Self::receive_event_timeout).
    fn try_receive_event(&mut self) -> Result<Option<Event<F, Duration>>, EspError> {
        Ok(self.poll())
    }

    /// Waits up to `timeout` for the next event; `None` when it runs out, or early when another
    /// thread [wakes](Twai::wake) the reader, during the wait or before it while the reader wasn't
    /// waiting. Nothing else ends it early: a change of error state that brings no event, say.
    fn receive_event_timeout(&mut self, timeout: Duration) -> Result<Option<Event<F, Duration>>, EspError> {
        let until = Instant::now() + timeout;
        loop {
            if let Some(event) = self.poll() {
                return Ok(Some(event));
            }
            if self.twai.take_wake() {
                return Ok(None);
            }
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(None);
            }
            let _ = self.twai.wait(left.min(LOOK_EVERY));
        }
    }
}

impl<F: ChannelFrame + Send> AsyncReceiveEvents<F> for ConfirmedChannel<F> {
    /// Waits as a task on this crate's executor ([`block_on`](crate::executor::block_on)) can:
    /// the future registers no waker, as the executor sleeps on the controller's queue, which is
    /// what fills when an event comes. Under another executor it would never be woken.
    ///
    /// # Errors
    ///
    /// Never.
    fn wait_event(&mut self) -> impl Future<Output = Result<(), EspError>> + Send {
        poll_fn(|_| {
            if self.ready.is_none() {
                self.ready = self.poll();
            }
            if self.ready.is_some() { Poll::Ready(Ok(())) } else { Poll::Pending }
        })
    }
}

impl<F: ChannelFrame> Recover for ConfirmedChannel<F> {
    type Error = EspError;

    /// Does nothing if the controller isn't bus-off, or its recovery has started.
    ///
    /// # Errors
    ///
    /// `ESP_ERR_INVALID_STATE` if the controller is stopped; else the driver's.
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
        statistics.tx_frames = Some(status.tx_sent.saturating_sub(self.aborted_counted_sent));
        statistics.rx_dropped = Some(status.dropped.wrapping_add(self.passed_over));
        statistics.rx_overruns = Some(status.overruns);
        statistics.arbitration_lost = Some(status.arbitration_lost);
        // By kind, when the driver's own count is there: that one has arbitration lost among them.
        statistics.bus_errors = status.bus_errors.is_some().then(|| status.bus_error_total());
        statistics.tx_failed = Some(status.tx_failed);
        Ok(statistics)
    }
}
