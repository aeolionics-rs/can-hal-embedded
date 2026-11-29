// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What a channel and its interrupt handler share, whichever controller: the
//! event queue, the transmissions outstanding, the bus state and the counts.
//!
//! The queue always keeps room for the report of every transmission
//! outstanding: a frame received, or a change of bus state, is dropped
//! rather than take it, and a transmission is refused ([`Shared::has_room`])
//! rather than be handed over without it. So each transmission gets its one
//! [`Event::Transmitted`], as [`ConfirmedTransmit`](can_hal::ConfirmedTransmit)
//! promises.

use can_common::Counts;
use can_common::ordering::{Done, Outstanding};
use can_common::queue::Queue;
use can_hal::{Abort, BusState, BusStatistics, Event, Failure, Outcome, Timestamped, TransmitId};

/// The events of `N`, at most `SLOTS` transmissions in the controller at
/// once, and the counts, for frames `F` stamped `T`.
pub(crate) struct Shared<F, T, const N: usize, const SLOTS: usize> {
    pub(crate) events: Queue<Event<F, T>, N>,
    pub(crate) outstanding: Outstanding<TransmitId, T, SLOTS>,
    next_id: u32,
    pub(crate) bus_state: BusState,
    pub(crate) counts: Counts,
    pub(crate) arbitration_lost: u32,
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

    /// Whether the queue has room for an event besides the reports owed.
    fn spare(&self) -> bool {
        self.events.free() > self.outstanding.len()
    }

    /// A frame received at `time`: queued, or dropped and counted if only the
    /// reports owed have room.
    pub(crate) fn received(&mut self, frame: F, time: T) {
        self.counts.received();
        if self.spare() {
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
                Done::GaveUp => {
                    self.counts.failed();
                    Outcome::Failed(Failure::GaveUp)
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
            if self.spare() {
                // There's room, just checked.
                let _ = self.events.push(Event::BusStateChanged(state));
            }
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
