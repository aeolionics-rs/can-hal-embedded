// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What a channel and its interrupt handler share, whichever controller: the
//! event queue, the transmissions outstanding, the bus state and the counts.
//!
//! The queue always keeps room for the report of every transmission
//! outstanding: any other event is dropped rather than take it, and a
//! transmission is refused ([`Shared::has_room`]) rather than be handed over
//! without it. So each transmission gets its one [`Event::Transmitted`], as
//! [`ConfirmedTransmit`](can_hal::ConfirmedTransmit) promises. Beyond that, a
//! change of bus state comes first, then of the warning level, then frames
//! received, and bus errors last.

use can_common::ordering::{Cause, Done, Outstanding};
use can_common::queue::Queue;
use can_common::{Counts, Warning};
use can_hal::{Abort, BusErrorKind, BusState, BusStatistics, Event, Failure, Outcome, Timestamped, TransmitId};

/// The events of `N`, at most `SLOTS` transmissions in the controller at
/// once, and the counts, for frames `F` stamped `T`.
pub(crate) struct Shared<F, T, const N: usize, const SLOTS: usize> {
    pub(crate) events: Queue<Event<F, T>, N>,
    pub(crate) outstanding: Outstanding<TransmitId, T, SLOTS>,
    next_id: u32,
    pub(crate) bus_state: BusState,
    pub(crate) counts: Counts,
    pub(crate) arbitration_lost: u32,
    /// Whether bus errors are reported as events.
    pub(crate) report_bus_errors: bool,
    /// Whether an error counter is at the warning level, as last read and
    /// as last reported.
    warning: Warning,
    /// The classic TWAI only: the frame in its one buffer was asked back, and whether the controller
    /// was seen to withdraw it before it started ([`twai`](crate::twai)'s `abort`).
    #[cfg(feature = "twai")]
    pub(crate) withdrawn: Option<Abort>,
    /// A transmission aborted that may have gone, reported [`Abort::Unconfirmed`].
    unconfirmed: Option<TransmitId>,
    /// The CAN FD controller only: recovery from bus-off was asked for, and
    /// the controller is still bus-off, as it reads throughout the recovery.
    #[cfg(feature = "canfd")]
    pub(crate) recovering: bool,
}

impl<F, T, const N: usize, const SLOTS: usize> Shared<F, T, N, SLOTS> {
    /// Nothing outstanding, nothing counted, error active.
    ///
    /// # Panics
    ///
    /// When `N` isn't more than `SLOTS`: there would be no room for a frame
    /// received while every transmit buffer is in use. At compile time when
    /// the state is a `static`.
    pub(crate) const fn new() -> Self {
        assert!(N > SLOTS, "the queue needs room for more events than there are transmissions outstanding");
        Self {
            events: Queue::new(),
            outstanding: Outstanding::new(),
            next_id: 0,
            bus_state: BusState::ErrorActive,
            counts: Counts::new(),
            arbitration_lost: 0,
            report_bus_errors: false,
            warning: Warning::new(),
            #[cfg(feature = "twai")]
            withdrawn: None,
            unconfirmed: None,
            #[cfg(feature = "canfd")]
            recovering: false,
        }
    }

    /// The frame in `slot`, asked back, has finished: aborted, for sure if `abort` says so, or
    /// perhaps sent.
    #[cfg(feature = "twai")]
    pub(crate) fn finish_withdrawn(&mut self, slot: u8, abort: Abort) {
        if let Some(finished) = self.outstanding.finish(slot, None)
            && abort == Abort::Unconfirmed
        {
            self.unconfirmed = Some(finished.id);
        }
    }

    /// The id of the next transmission.
    pub(crate) fn take_id(&mut self) -> TransmitId {
        let id = TransmitId(self.next_id);
        self.next_id = self.next_id.wrapping_add(1);
        id
    }

    /// Whether another transmission, `capacity` at most, may be handed over:
    /// fewer are outstanding, and the queue has room for its report too.
    pub(crate) fn has_room(&self, capacity: usize) -> bool {
        let outstanding = self.outstanding.len();
        outstanding < capacity && !self.outstanding.is_full() && self.events.free() > outstanding
    }

    /// Whether the queue has room for an event besides the reports owed and
    /// `kept` more, for the events that come before it.
    fn spare(&self, kept: usize) -> bool {
        self.events.free() > self.outstanding.len() + kept
    }

    /// A frame received at `time`: queued, or dropped and counted if only the
    /// reports owed and a change of state and of warning have room.
    pub(crate) fn received(&mut self, frame: F, time: T) {
        self.counts.received();
        if self.spare(2) {
            // There's room, just checked.
            let _ = self.events.push(Event::Received(Timestamped::new(frame, time)));
        } else {
            self.counts.dropped();
        }
    }

    /// A frame received that can't be one of can-hal's: dropped and counted.
    pub(crate) fn dropped(&mut self) {
        self.counts.received();
        self.counts.dropped();
    }

    /// Frames the controller's receive buffer lost, full.
    pub(crate) fn overrun(&mut self) {
        // Counted as dropped too.
        self.counts.overrun();
    }

    /// Queues the reports of the oldest transmissions, as far as they have
    /// finished, in the order they were handed over.
    pub(crate) fn report(&mut self) {
        while let Some((id, done)) = self.outstanding.pop_report() {
            let outcome = match done {
                Done::Sent(time) => {
                    self.counts.sent();
                    Outcome::Sent(time)
                }
                // The C5's controller says a frame was aborted only if it
                // never started; the S3's, only when its abort was seen to
                // take effect at once, or else it may have gone.
                Done::Aborted if self.unconfirmed == Some(id) => {
                    self.unconfirmed = None;
                    Outcome::Aborted(Abort::Unconfirmed)
                }
                Done::Aborted => Outcome::Aborted(Abort::Confirmed),
                Done::GaveUp(cause) => {
                    self.counts.failed();
                    Outcome::Failed(failure(cause))
                }
            };
            // Room was kept for it.
            let _ = self.events.push(Event::Transmitted { id, outcome });
        }
    }

    /// The bus state now: a change is queued if there's room besides the
    /// reports owed, and is readable with `BusStatus` either way.
    pub(crate) fn set_bus_state(&mut self, state: BusState) {
        #[cfg(feature = "canfd")]
        if state != BusState::BusOff {
            self.recovering = false;
        }
        if state != self.bus_state {
            self.bus_state = state;
            if self.spare(0) {
                // There's room, just checked.
                let _ = self.events.push(Event::BusStateChanged(state));
            }
        }
    }

    /// Whether an error counter is at the warning level now: a change is
    /// queued if there's room besides the reports owed and a change of
    /// state, or else on a later call, merged with any change meanwhile.
    pub(crate) fn set_warning(&mut self, level: bool) {
        self.warning.update(level);
        if self.spare(1)
            && let Some(level) = self.warning.take_change()
        {
            // There's room, just checked.
            let _ = self.events.push(Event::ErrorWarning(level));
        }
    }

    /// A bus error of `kind`: counted, and queued if reported and there's
    /// room besides everything else.
    pub(crate) fn bus_error(&mut self, kind: BusErrorKind) {
        self.counts.bus_error();
        if self.report_bus_errors && self.spare(3) {
            // There's room, just checked.
            let _ = self.events.push(Event::BusError(kind));
        }
    }

    /// The counts so far, as can-hal's.
    pub(crate) fn statistics(&self) -> BusStatistics {
        let counts = self.counts;
        let mut statistics = BusStatistics::default();
        statistics.rx_frames = Some(counts.rx_frames);
        statistics.tx_frames = Some(counts.tx_frames);
        statistics.rx_dropped = Some(counts.rx_dropped);
        statistics.rx_overruns = Some(counts.rx_overruns);
        statistics.arbitration_lost = Some(u64::from(self.arbitration_lost));
        statistics.bus_errors = Some(counts.bus_errors);
        statistics.tx_failed = Some(counts.tx_failed);
        statistics
    }
}

/// Why a transmission was given up, as can-hal reports it.
const fn failure(cause: Cause) -> Failure {
    match cause {
        Cause::ArbitrationLost => Failure::ArbitrationLost,
        Cause::BusError => Failure::BusError,
        Cause::BusOff => Failure::BusOff,
        _ => Failure::GaveUp,
    }
}
