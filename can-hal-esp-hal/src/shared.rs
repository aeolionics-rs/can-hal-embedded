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
        self.counts.rx_frames = self.counts.rx_frames.wrapping_add(1);
        if self.spare() {
            // There's room, just checked.
            let _ = self.events.push(Event::Received(Timestamped::new(frame, time)));
        } else {
            self.counts.rx_dropped = self.counts.rx_dropped.wrapping_add(1);
        }
    }

    /// A frame received that can't be one of can-hal's: dropped and counted.
    pub(crate) fn dropped(&mut self) {
        self.counts.rx_frames = self.counts.rx_frames.wrapping_add(1);
        self.counts.rx_dropped = self.counts.rx_dropped.wrapping_add(1);
    }

    /// Frames the controller's receive buffer lost, full.
    pub(crate) fn overrun(&mut self) {
        self.counts.rx_overruns = self.counts.rx_overruns.wrapping_add(1);
        self.counts.rx_dropped = self.counts.rx_dropped.wrapping_add(1);
    }

    /// Queues the reports of the oldest transmissions, as far as they have
    /// finished, in the order they were handed over.
    pub(crate) fn report(&mut self) {
        while let Some((id, done)) = self.outstanding.pop_report() {
            let outcome = match done {
                Done::Sent(time) => {
                    self.counts.tx_frames = self.counts.tx_frames.wrapping_add(1);
                    Outcome::Sent(time)
                }
                // Both controllers say a frame was aborted only if it never
                // started; one that had started finishes sent or failed.
                Done::Aborted => Outcome::Aborted(Abort::Confirmed),
                Done::GaveUp => {
                    self.counts.tx_failed = self.counts.tx_failed.wrapping_add(1);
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
        statistics.rx_frames = Some(u64::from(counts.rx_frames));
        statistics.tx_frames = Some(u64::from(counts.tx_frames));
        statistics.rx_dropped = Some(u64::from(counts.rx_dropped));
        statistics.rx_overruns = Some(u64::from(counts.rx_overruns));
        statistics.arbitration_lost = Some(u64::from(self.arbitration_lost));
        statistics.bus_errors = Some(u64::from(counts.bus_errors));
        statistics.tx_failed = Some(u64::from(counts.tx_failed));
        statistics
    }
}
