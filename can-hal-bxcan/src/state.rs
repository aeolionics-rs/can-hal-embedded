// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! What the channel and the interrupt handler share: the event queue, the
//! outstanding transmissions and the counts, behind a critical section.

use core::cell::RefCell;
use core::task::Waker;

use can_hal::{BusErrorKind, BusState, CanFrame, Event, Timestamped, TransmitId};
use critical_section::Mutex;

use crate::Clock;
use crate::frame::{self, Words};
use crate::order::{MAILBOXES, Outstanding, outcome};
use crate::registers::{ESR_BOFF, ESR_EPVF, ESR_EWGF, ESR_LEC_SHIFT, LEC_SOFTWARE, MSR_ERRI, RFR_FMP, RFR_FOVR, RFR_RFOM, RegisterBlock, Regs, tsr_abrq, tsr_alst, tsr_rqcp, tsr_terr, tsr_txok};
use can_common::ordering::Cause;
use can_common::queue::Queue;
use can_common::{Counts, Warning};

/// The state a [`Can`](crate::Can) channel shares with its interrupt handler,
/// with room for `N` events. Declare one per controller as a `static`, give it
/// to [`Can::new`](crate::Can::new), and call [`on_interrupt`](Self::on_interrupt)
/// from the controller's interrupt handlers.
pub struct State<C: Clock, const N: usize> {
    inner: Mutex<RefCell<Inner<C::Instant, N>>>,
}

pub(crate) struct Inner<T, const N: usize> {
    pub(crate) regs: Option<Regs>,
    pub(crate) events: Queue<Event<CanFrame, T>, N>,
    pub(crate) outstanding: Outstanding<T>,
    pub(crate) next_id: u32,
    pub(crate) bus_state: BusState,
    /// Whether recovery from bus-off was started and the controller is
    /// still bus-off: its error state can't tell, as it reads bus-off
    /// throughout the recovery.
    pub(crate) recovering: bool,
    pub(crate) waker: Option<Waker>,
    pub(crate) counts: Counts,
    /// Whether bus errors are reported as events.
    pub(crate) report_bus_errors: bool,
    /// The filter banks in use.
    pub(crate) filter_banks: usize,
    /// Whether an error counter is at the warning level, as last read and
    /// as last reported.
    warning: Warning,
}

/// Something that happened, with the bit-time stamp of its start of frame.
#[derive(Clone)]
enum Happening {
    Finished { mailbox: u8, sent: bool, cause: Cause },
    Received(CanFrame),
}

/// At most three transmissions and three frames in each receive FIFO.
const MAX_HAPPENINGS: usize = MAILBOXES + 6;

impl<C: Clock, const N: usize> State<C, N> {
    /// A state with no controller yet.
    ///
    /// # Panics
    ///
    /// When `N` is 3 or less, too few for the transmission reports: at compile
    /// time when the state is a `static`.
    #[must_use]
    pub const fn new() -> Self {
        assert!(N > MAILBOXES, "the queue needs room for more events than there are mailboxes");
        Self {
            inner: Mutex::new(RefCell::new(Inner {
                regs: None,
                events: Queue::new(),
                outstanding: Outstanding::new(),
                next_id: 0,
                bus_state: BusState::ErrorActive,
                recovering: false,
                waker: None,
                report_bus_errors: false,
                filter_banks: 0,
                warning: Warning::new(),
                counts: Counts::new(),
            })),
        }
    }

    pub(crate) fn with<R>(&self, f: impl FnOnce(&mut Inner<C::Instant, N>) -> R) -> R {
        critical_section::with(|cs| f(&mut self.inner.borrow_ref_mut(cs)))
    }

    /// Handles the controller's interrupts: transmissions finished, frames
    /// received, receive overruns and error state changes. Call it from every
    /// interrupt handler of the controller (on the STM32F0 all four share one
    /// vector).
    pub fn on_interrupt(&self) {
        self.with(|inner| {
            let Some(regs) = inner.regs else { return };
            let now = C::now();
            inner.handle(regs.get(), &now);
            if let Some(waker) = inner.waker.take() {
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

impl<T: Clone, const N: usize> Inner<T, N> {
    pub(crate) fn handle(&mut self, r: &RegisterBlock, now: &T) {
        let mut happened: [Option<(u16, Happening)>; MAX_HAPPENINGS] = [const { None }; MAX_HAPPENINGS];
        let mut count = 0;

        // Finished transmissions. Clearing RQCP clears TXOK with it, so TSR is
        // read first.
        let tsr = r.tsr.read();
        for (mailbox, tx) in r.tx.iter().enumerate() {
            if tsr & tsr_rqcp(mailbox) != 0 {
                r.tsr.write(tsr_rqcp(mailbox));
                let time = (tx.tdtr.read() >> 16) as u16;
                // Why it ended unsent, if it did: bus-off, on which the
                // channel aborts what is outstanding, or else the last
                // attempt's failure.
                let cause = if bus_state(r.esr.read()) == BusState::BusOff {
                    Cause::BusOff
                } else if tsr & tsr_alst(mailbox) != 0 {
                    Cause::ArbitrationLost
                } else if tsr & tsr_terr(mailbox) != 0 {
                    Cause::BusError
                } else {
                    Cause::Unknown
                };
                #[allow(clippy::cast_possible_truncation)] // three mailboxes
                let finished = Happening::Finished {
                    mailbox: mailbox as u8,
                    sent: tsr & tsr_txok(mailbox) != 0,
                    cause,
                };
                happened[count] = Some((time, finished));
                count += 1;
            }
        }

        // Received frames, three at most in each FIFO.
        for (fifo, rx) in r.rx.iter().enumerate() {
            for _ in 0..3 {
                let rfr = r.rfr[fifo].read();
                if rfr & RFR_FOVR != 0 {
                    r.rfr[fifo].write(RFR_FOVR);
                    self.counts.overrun();
                }
                if rfr & RFR_FMP == 0 {
                    break;
                }
                let words = Words {
                    ir: rx.rir.read(),
                    dtr: rx.rdtr.read(),
                    dlr: rx.rdlr.read(),
                    dhr: rx.rdhr.read(),
                };
                r.rfr[fifo].write(RFR_RFOM);
                happened[count] = Some((frame::time(&words), Happening::Received(frame::decode(words))));
                count += 1;
            }
        }

        // Into the order they had on the bus, by start of frame. The stamps
        // are 16 bits of bit time, so ordering by difference holds while they
        // span less than 32768 bits (65 ms at 500 kbit/s).
        //
        // An insertion sort: there are nine at most, and the slice sort, once
        // the compiler stops inlining it (at opt-level "z"), takes over a
        // kilobyte of interrupt stack for its scratch space.
        let happened = &mut happened[..count];
        if let Some(&Some((reference, _))) = happened.first() {
            #[allow(clippy::cast_possible_wrap)] // the difference, as a signed offset
            let key = |h: &Option<(u16, Happening)>| h.as_ref().map(|&(time, _)| time.wrapping_sub(reference) as i16);
            for i in 1..happened.len() {
                let mut j = i;
                while j > 0 && key(&happened[j - 1]) > key(&happened[j]) {
                    happened.swap(j - 1, j);
                    j -= 1;
                }
            }
        }
        for (_, happening) in happened.iter_mut().filter_map(Option::take) {
            match happening {
                Happening::Finished { mailbox, sent, cause } => {
                    if sent {
                        self.counts.sent();
                    }
                    if sent {
                        self.outstanding.finish(mailbox, Some(now.clone()));
                    } else {
                        self.outstanding.give_up(mailbox, cause);
                    }
                    self.push_reports();
                }
                Happening::Received(frame) => self.push_received(frame, now),
            }
        }

        // Error state. ERRI is set when the controller reached the warning
        // level, became error passive or went bus-off; there is no interrupt
        // for going back, so the state is also checked as events are read
        // (and the counters fall only as frames go through, which
        // interrupt).
        if r.msr.read() & MSR_ERRI != 0 {
            r.msr.write(MSR_ERRI);
        }
        // A bus error, counted, and reported when asked. The code is then
        // marked as set by software, so that the next error shows as new.
        if let Some(kind) = bus_error_kind((r.esr.read() >> ESR_LEC_SHIFT) & 0b111) {
            r.esr.write(LEC_SOFTWARE << ESR_LEC_SHIFT);
            self.counts.bus_error();
            // Left out first when room is short: after the reports, a change
            // of state or warning, and received frames.
            if self.report_bus_errors && self.events.free() > self.outstanding.len() + 3 {
                let _ = self.events.push(Event::BusError(kind));
            }
        }
        self.update_bus_state(r);
    }

    /// Queues the reports of the transmissions that are next in order.
    fn push_reports(&mut self) {
        while let Some((id, done)) = self.outstanding.pop_report() {
            let outcome = outcome(done);
            if matches!(outcome, can_hal::Outcome::Failed(_)) {
                self.counts.failed();
            }
            // There is always room: received frames leave space for every
            // outstanding report, a change of bus state and of warning.
            let _ = self.events.push(Event::Transmitted { id, outcome });
        }
    }

    fn push_received(&mut self, frame: CanFrame, now: &T) {
        self.counts.received();
        if self.events.free() > self.outstanding.len() + 2 {
            let _ = self.events.push(Event::Received(Timestamped::new(frame, now.clone())));
        } else {
            self.counts.dropped();
        }
    }

    /// Reads the error state, queuing a change of it or of the warning
    /// level. On going bus-off, the controller would hold its transmissions
    /// until it recovers; they are aborted instead, and so reported as given
    /// up.
    pub(crate) fn update_bus_state(&mut self, r: &RegisterBlock) {
        let esr = r.esr.read();
        self.warning.update(esr & ESR_EWGF != 0);
        let state = bus_state(esr);
        if state != BusState::BusOff {
            self.recovering = false;
        }
        if state != self.bus_state {
            self.bus_state = state;
            if state == BusState::BusOff {
                for mailbox in self.outstanding.unfinished() {
                    r.tsr.write(tsr_abrq(usize::from(mailbox)));
                }
            }
            let _ = self.events.push(Event::BusStateChanged(state));
        }
        self.report_warning();
    }

    /// Queues the warning level if it has changed since last reported, and
    /// there is room for it beside the outstanding reports and a change of
    /// state; otherwise it waits for the next look, merged with any change
    /// meanwhile.
    fn report_warning(&mut self) {
        if self.events.free() > self.outstanding.len() + 1
            && let Some(level) = self.warning.take_change()
        {
            let _ = self.events.push(Event::ErrorWarning(level));
        }
    }

    /// Forgets the warning level, as after a reset, without reporting it.
    pub(crate) fn forget_warning(&mut self) {
        self.warning.forget();
    }

    pub(crate) fn take_id(&mut self) -> TransmitId {
        let id = TransmitId(self.next_id);
        self.next_id = self.next_id.wrapping_add(1);
        id
    }
}

/// The bus error a last error code (ESR's LEC) stands for, if any.
const fn bus_error_kind(lec: u32) -> Option<BusErrorKind> {
    Some(match lec {
        1 => BusErrorKind::Stuff,
        2 => BusErrorKind::Form,
        3 => BusErrorKind::Acknowledgement,
        4 => BusErrorKind::BitRecessive,
        5 => BusErrorKind::BitDominant,
        6 => BusErrorKind::Crc,
        _ => return None,
    })
}

/// The bus state ESR describes.
pub(crate) const fn bus_state(esr: u32) -> BusState {
    if esr & ESR_BOFF != 0 {
        BusState::BusOff
    } else if esr & ESR_EPVF != 0 {
        BusState::ErrorPassive
    } else {
        BusState::ErrorActive
    }
}
