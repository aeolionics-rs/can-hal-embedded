// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! A [can-hal](can_hal) backend for bxCAN, the classic CAN controller of many
//! STM32 microcontrollers (F0, F1, F3, F4, F7, L4 and others) and of chips
//! compatible with them.
//!
//! The channel confirms its transmissions: it implements can-hal's
//! [`ConfirmedTransmit`] and [`ReceiveEvents`] for [`CanFrame`], reporting each
//! frame [`Sent`](can_hal::Outcome::Sent) once the controller says it was
//! transmitted and acknowledged (bxCAN's TXOK), and interleaving those reports
//! with the frames received in the order they started on the bus. It also
//! implements [`BusStatus`], [`Recover`] and [`Statistics`].
//!
//! The crate drives the controller's registers itself and depends on no HAL:
//! the application enables the controller's clock, sets up its pins, and
//! calls [`State::on_interrupt`] from its interrupt handlers. Frames keep
//! their DLC, 9 to 15 included, and received remote frames carry no data.
//!
//! ```ignore
//! static STATE: State<MyClock, 32> = State::new();
//!
//! // The controller's clock is on, its pins are set to CAN.
//! let peripheral = unsafe { Peripheral::new(0x4000_6400) };
//! let timing = BitTiming::solve(48_000_000, 500_000, SamplePoint::from_per_mille(875))?;
//! let mut can = Can::new(peripheral, &STATE, Config::new(timing))?;
//! // Unmask the controller's interrupt, whose handler calls STATE.on_interrupt().
//! can.start();
//! ```

#![no_std]

#[cfg(test)]
extern crate std;

mod frame;
mod order;
mod registers;
mod state;
mod timing;

use core::fmt;
use core::future::poll_fn;
use core::task::Poll;
use core::time::Duration;

use can_hal::{AbortError, BusState, BusStatistics, BusStatus, CanFrame, CanId, ConfirmedTransmit, ErrorCounters, Event, Filter, Filterable, ReceiveEvents, Recover, Statistics, TransmitId, TryTransmitError};

pub use state::State;
pub use timing::BitTiming;

use can_common::queue::Queue;
use order::{MAILBOXES, Outstanding};
use registers::{
    BTR_LBKM, BTR_SILM, FMR_FINIT, IER_BOFIE, IER_EPVIE, IER_ERRIE, IER_EWGIE, IER_FMPIE0, IER_FMPIE1, IER_FOVIE0, IER_FOVIE1, IER_LECIE, IER_TMEIE, IR_TXRQ, MCR_INRQ, MCR_NART, MCR_SLEEP, MCR_TTCM, MCR_TXFP, MSR_INAK, MSR_SLAK, RFR_FMP, RFR_FOVR,
    RFR_RFOM, Reg, RegisterBlock, Regs, tsr_abrq, tsr_tme,
};
pub use registers::{FILTER_BANKS, MAX_FILTER_BANKS};
use registers::{FR_EXID_SHIFT, FR_IDE, FR_STID_SHIFT};

pub use can_common::Clock;

/// A bxCAN controller's registers, not yet configured.
pub struct Peripheral(Regs);

impl Peripheral {
    /// The controller whose register block is at `address`: on the STM32F0,
    /// `0x4000_6400`.
    ///
    /// # Safety
    ///
    /// `address` must be a bxCAN controller's, and nothing else may use that
    /// controller while this, or the [`Can`] made from it, exists.
    #[must_use]
    pub const unsafe fn new(address: usize) -> Self {
        // SAFETY: passed on from the caller.
        Self(unsafe { Regs::new(address) })
    }
}

/// What the controller does with the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mode {
    /// Takes part in the bus.
    #[default]
    Normal,
    /// Listens and never transmits or acknowledges: transmit requests wait.
    Silent,
    /// Receives its own frames and drives them on the bus too, but ignores
    /// what the bus carries.
    Loopback,
    /// Receives its own frames and neither drives the bus nor listens to it:
    /// a self-test, safe whatever the pins are wired to.
    SilentLoopback,
}

/// How to set up the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The nominal bit timing.
    pub timing: BitTiming,
    /// The mode.
    pub mode: Mode,
    /// Whether the controller retries a frame until it is sent (the CAN
    /// default), or tries once and gives up (single-shot).
    pub retransmit: bool,
    /// Whether to report each bus error, through [`Can::next_bus_error`].
    /// Off by default: on a faulty bus there can be thousands a second.
    pub bus_errors: bool,
    /// How many filter banks the channel uses, each in 32-bit mask mode on
    /// FIFO 0 and holding one live filter ([`Filterable`]): 1 to
    /// [`MAX_FILTER_BANKS`], as many as the part has; with none,
    /// [`FILTER_BANKS`].
    pub filter_banks: Option<usize>,
}

impl Config {
    /// A normal channel with the given timing, retrying frames until sent.
    #[must_use]
    pub const fn new(timing: BitTiming) -> Self {
        Self {
            timing,
            mode: Mode::Normal,
            retransmit: true,
            bus_errors: false,
            filter_banks: None,
        }
    }

    /// The same, using `banks` filter banks.
    #[must_use]
    pub const fn with_filter_banks(mut self, banks: usize) -> Self {
        self.filter_banks = Some(banks);
        self
    }

    /// The same, in `mode`.
    #[must_use]
    pub const fn with_mode(mut self, mode: Mode) -> Self {
        self.mode = mode;
        self
    }

    /// The same, retrying frames or not.
    #[must_use]
    pub const fn with_retransmit(mut self, retransmit: bool) -> Self {
        self.retransmit = retransmit;
        self
    }

    /// The same, reporting bus errors or not.
    #[must_use]
    pub const fn with_bus_errors(mut self, bus_errors: bool) -> Self {
        self.bus_errors = bus_errors;
        self
    }
}

/// A bus error the controller saw, from its last error code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum BusError {
    /// More than five equal bits in a row.
    Stuff,
    /// A fixed-form field held an illegal bit.
    Form,
    /// The frame it sent wasn't acknowledged.
    Acknowledgement,
    /// It sent a recessive bit and read back a dominant one.
    BitRecessive,
    /// It sent a dominant bit and read back a recessive one.
    BitDominant,
    /// A received frame's CRC didn't match.
    Crc,
}

impl BusError {
    /// The error a last error code (ESR's LEC) stands for, if any.
    pub(crate) const fn from_lec(lec: u32) -> Option<Self> {
        Some(match lec {
            1 => Self::Stuff,
            2 => Self::Form,
            3 => Self::Acknowledgement,
            4 => Self::BitRecessive,
            5 => Self::BitDominant,
            6 => Self::Crc,
            _ => return None,
        })
    }
}

/// Why the controller gave up on a frame, as [`Can::failure_cause`] tells
/// it: bxCAN marks each mailbox's last attempt (TSR's ALST and TERR).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum FailureCause {
    /// Its last attempt lost arbitration.
    LostArbitration,
    /// Its last attempt failed on an error (see [`Can::next_bus_error`]
    /// for which, when bus errors are reported).
    Error,
}

/// The errors of this backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// A bit timing outside bxCAN's ranges, or one that gives no bit rate.
    InvalidTiming,
    /// The controller didn't enter or leave initialisation mode: its clock may
    /// be off, or, leaving it, the bus not idle.
    InitTimeout,
    /// The [`State`] already serves a channel.
    StateInUse,
    /// More filters than there are filter banks in use
    /// ([`Config::with_filter_banks`]): none were applied, and the channel
    /// accepts everything.
    TooManyFilters,
    /// A number of filter banks outside 1 to [`MAX_FILTER_BANKS`].
    FilterBanksOutOfRange,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidTiming => "bit timing out of bxCAN's range",
            Self::InitTimeout => "the controller didn't change mode",
            Self::StateInUse => "the state already serves a channel",
            Self::TooManyFilters => "more filters than filter banks",
            Self::FilterBanksOutOfRange => "filter banks out of range",
        })
    }
}

impl core::error::Error for Error {}

/// Polls of the status register before giving up on a mode change: far
/// longer than the few bit times entering initialisation takes.
const MODE_CHANGE_POLLS: u32 = 1_000_000;

/// A bxCAN channel with confirmed transmission.
///
/// Its events are read with [`ReceiveEvents`], or asynchronously with
/// [`next_event`](Self::next_event).
pub struct Can<C: Clock + 'static, const N: usize> {
    regs: Regs,
    state: &'static State<C, N>,
}

impl<C: Clock, const N: usize> Can<C, N> {
    /// Configures the controller and binds it to `state`, leaving it in
    /// initialisation mode: unmask its interrupts, then [`start`](Self::start)
    /// it. Every identifier is received, into FIFO 0.
    ///
    /// Frames go on the bus in the order they are handed over (bxCAN's
    /// chronological mode, not by identifier).
    ///
    /// # Errors
    ///
    /// [`Error::FilterBanksOutOfRange`] for a number of filter banks outside 1
    /// to [`MAX_FILTER_BANKS`], [`Error::InitTimeout`] if the controller
    /// doesn't enter initialisation mode, and [`Error::StateInUse`] if
    /// `state` already serves a channel.
    #[expect(clippy::needless_pass_by_value, reason = "taking the Peripheral is what makes the channel the controller's only user")]
    pub fn new(peripheral: Peripheral, state: &'static State<C, N>, config: Config) -> Result<Self, Error> {
        let Peripheral(regs) = peripheral;
        let banks = filter_banks(&config)?;
        let r = regs.get();
        initialize(r, config)?;
        state.with(|inner| {
            if inner.regs.is_some() {
                return Err(Error::StateInUse);
            }
            inner.regs = Some(regs);
            inner.report_bus_errors = config.bus_errors;
            inner.filter_banks = banks;
            Ok(())
        })?;
        lay_out_filters(r, banks);
        r.ier.write(interrupts(config));
        Ok(Self { regs, state })
    }

    fn registers(&self) -> &RegisterBlock {
        self.regs.get()
    }

    /// Brings the controller up again as [`new`](Self::new) did, in
    /// initialisation mode with `config`, and forgets everything before:
    /// frames not finished (they are not reported), events not taken
    /// (received frames among them), frames waiting in the receive FIFOs and
    /// the filters set, which accept everything again. Statistics carry on,
    /// and transmit identifiers keep counting, so none from before can match
    /// a frame sent after.
    ///
    /// Only a reset of the peripheral clears the error counters (RM0091 gives
    /// the master reset bit only the `FMP` bits and `CAN_MCR`): for a start
    /// with nothing carried over, reset the controller through RCC
    /// (`CANRST`), its clock left on, just before calling this.
    ///
    /// # Errors
    ///
    /// [`Error::InitTimeout`] if the controller doesn't enter initialisation
    /// mode.
    pub fn reinitialize(&mut self, config: Config) -> Result<(), Error> {
        let banks = filter_banks(&config)?;
        let r = self.registers();
        r.ier.write(0);
        initialize(r, config)?;
        // Laid out afresh, whether or not their number changed: a reset of
        // the peripheral, as advised above, clears the banks, leaving filter
        // initialisation on and so reception off.
        self.state.with(|inner| inner.filter_banks = banks);
        lay_out_filters(r, banks);
        for fifo in &r.rfr {
            release_all(fifo);
        }
        self.state.with(|inner| {
            inner.events = Queue::new();
            inner.outstanding = Outstanding::new();
            inner.bus_state = BusState::ErrorActive;
            inner.recovering = false;
            inner.warning.forget();
            inner.report_bus_errors = config.bus_errors;
            inner.bus_error = None;
        });
        r.ier.write(interrupts(config));
        Ok(())
    }

    /// Stops the controller: aborts the transmissions outstanding, whose
    /// reports follow (`Aborted`, or `Sent` if a frame was already on its
    /// way), and enters initialisation mode, leaving the bus. [`start`](Self::start)
    /// rejoins it.
    ///
    /// # Errors
    ///
    /// [`Error::InitTimeout`] if the controller doesn't enter initialisation
    /// mode.
    pub fn stop(&mut self) -> Result<(), Error> {
        let regs = self.regs;
        self.state.with(|inner| {
            for mailbox in inner.outstanding.abort_unfinished() {
                regs.get().tsr.write(tsr_abrq(usize::from(mailbox)));
            }
        });
        // A mailbox empties once its frame is aborted, or sent.
        let r = self.registers();
        let empty = tsr_tme(0) | tsr_tme(1) | tsr_tme(2);
        for _ in 0..MODE_CHANGE_POLLS {
            if r.tsr.read() & empty == empty {
                break;
            }
            core::hint::spin_loop();
        }
        r.mcr.modify(|mcr| mcr | MCR_INRQ);
        wait_for(r, MSR_INAK, MSR_INAK)
    }

    /// Stops the controller if it is running and sets it up afresh with
    /// `config`, leaving it stopped: then [`start`](Self::start) it.
    ///
    /// A channel set up afresh counts as error active. The error counters
    /// carry over, though, so if they still say otherwise, the first read of
    /// the state after this reports the change.
    ///
    /// # Errors
    ///
    /// [`Error::InitTimeout`] if the controller doesn't enter initialisation
    /// mode.
    pub fn reconfigure(&mut self, config: Config) -> Result<(), Error> {
        let banks = filter_banks(&config)?;
        self.stop()?;
        configure(self.registers(), config);
        self.set_filter_banks(banks);
        self.registers().ier.write(interrupts(config));
        self.state.with(|inner| {
            inner.report_bus_errors = config.bus_errors;
            inner.bus_error = None;
            inner.bus_state = BusState::ErrorActive;
            inner.recovering = false;
            inner.warning.forget();
        });
        Ok(())
    }

    /// Records the filter banks for a configuration: the filters set stay if
    /// the number doesn't change, and the banks are laid out afresh
    /// (everything accepted) if it does.
    fn set_filter_banks(&self, banks: usize) {
        let r = self.registers();
        self.state.with(|inner| {
            if inner.filter_banks != banks {
                inner.filter_banks = banks;
                lay_out_filters(r, banks);
            }
        });
    }

    /// Leaves initialisation mode. The controller joins the bus once it has
    /// seen it idle (11 recessive bits); in silent loopback, at once.
    pub fn start(&mut self) {
        self.registers().mcr.modify(|mcr| mcr & !MCR_INRQ);
    }

    /// A read-only view of the channel's error state, to read it without
    /// the channel.
    #[must_use]
    pub const fn status(&self) -> Status {
        Status { regs: self.regs }
    }

    /// Whether the controller has joined the bus since [`start`](Self::start).
    #[must_use]
    pub fn is_synchronized(&self) -> bool {
        self.registers().msr.read() & MSR_INAK == 0
    }

    /// The next bus error, waiting for one, when the channel was configured
    /// to report them ([`Config::bus_errors`]); otherwise it waits for ever.
    /// Errors that come faster than they are read are counted
    /// ([`Statistics`]) but only the latest is kept.
    pub async fn next_bus_error(&self) -> BusError {
        poll_fn(|cx| {
            self.state.with(|inner| {
                if let Some(error) = inner.bus_error.take() {
                    Poll::Ready(error)
                } else {
                    inner.error_waker = Some(cx.waker().clone());
                    Poll::Pending
                }
            })
        })
        .await
    }

    /// Whether either error counter is at the warning level (96 or more)
    /// once that has changed since the last call, waiting for a change. It
    /// changes with the counters, so not in step with
    /// [`Event::BusStateChanged`]: it is still set when the channel becomes
    /// error passive or goes bus-off (can-hal's [`BusState`] has no warning
    /// state). Changes that come faster than they are read are merged, so a
    /// change and back may go unseen.
    pub async fn next_warning_change(&self) -> bool {
        let regs = self.regs;
        poll_fn(|cx| {
            self.state.with(|inner| {
                inner.update_bus_state(regs.get());
                inner.warning.poll_change(cx)
            })
        })
        .await
    }

    /// Why the controller gave up on transmission `id`, reported
    /// [`Failed`](can_hal::Outcome::Failed), if it said; taken, so asked
    /// once. Only the latest few are kept: ask as the report is read.
    #[must_use]
    pub fn failure_cause(&self, id: TransmitId) -> Option<FailureCause> {
        self.state.with(|inner| inner.take_cause(id))
    }

    /// The next event, waiting for one.
    pub async fn next_event(&self) -> Event<CanFrame, C::Instant> {
        let regs = self.regs;
        poll_fn(|cx| {
            self.state.with(|inner| {
                inner.update_bus_state(regs.get());
                if let Some(event) = inner.events.pop() {
                    Poll::Ready(event)
                } else {
                    inner.waker = Some(cx.waker().clone());
                    Poll::Pending
                }
            })
        })
        .await
    }
}

/// The interrupts `config` needs: transmissions finished, frames received,
/// overruns, error warning, error passive and bus-off, and each bus error if
/// reported.
const fn interrupts(config: Config) -> u32 {
    let base = IER_TMEIE | IER_FMPIE0 | IER_FMPIE1 | IER_FOVIE0 | IER_FOVIE1 | IER_EWGIE | IER_EPVIE | IER_BOFIE | IER_ERRIE;
    if config.bus_errors { base | IER_LECIE } else { base }
}

/// Takes the controller out of sleep into initialisation mode and
/// configures it; the filters stay as they are.
fn initialize(r: &RegisterBlock, config: Config) -> Result<(), Error> {
    r.mcr.modify(|mcr| (mcr & !MCR_SLEEP) | MCR_INRQ);
    wait_for(r, MSR_INAK | MSR_SLAK, MSR_INAK)?;
    configure(r, config);
    Ok(())
}

/// The filter banks `config` asks for, checked.
fn filter_banks(config: &Config) -> Result<usize, Error> {
    let banks = config.filter_banks.unwrap_or(FILTER_BANKS);
    if banks == 0 || banks > MAX_FILTER_BANKS {
        return Err(Error::FilterBanksOutOfRange);
    }
    Ok(banks)
}

/// The first `banks` banks' bits in the filter registers.
const fn bank_bits(banks: usize) -> u32 {
    if banks >= 32 { u32::MAX } else { (1 << banks) - 1 }
}

/// Lays out the first `banks` filter banks, in filter initialisation mode:
/// each in 32-bit mask mode (`FS1R` set, `FM1R` clear) on FIFO 0 (`FFA1R`
/// clear), then accepting everything. Scale, mode and FIFO can change only
/// here; a bank's identifier and mask can change at any time while the bank
/// is off.
fn lay_out_filters(r: &RegisterBlock, banks: usize) {
    let bits = bank_bits(banks);
    r.fmr.modify(|fmr| fmr | FMR_FINIT);
    r.fa1r.modify(|v| v & !bits);
    r.fm1r.modify(|v| v & !bits);
    r.fs1r.modify(|v| v | bits);
    r.ffa1r.modify(|v| v & !bits);
    r.fmr.modify(|fmr| fmr & !FMR_FINIT);
    accept_all(r, banks);
}

/// A filter as a 32-bit mask bank's identifier and mask registers: the
/// identifier in place, and IDE compared, so a filter for one identifier
/// kind never matches the other; RTR not compared, so remote frames are
/// filtered like data ones.
fn bank_values(filter: &Filter) -> (u32, u32) {
    match filter.id {
        CanId::Standard(id) => ((u32::from(id) & 0x7FF) << FR_STID_SHIFT, ((filter.mask & 0x7FF) << FR_STID_SHIFT) | FR_IDE),
        CanId::Extended(id) => (((id & 0x1FFF_FFFF) << FR_EXID_SHIFT) | FR_IDE, ((filter.mask & 0x1FFF_FFFF) << FR_EXID_SHIFT) | FR_IDE),
    }
}

/// Writes `filters` into the first `banks` banks, one each, the rest off:
/// each bank off while its values change.
fn write_filters(r: &RegisterBlock, banks: usize, filters: &[(u32, u32)]) {
    for index in 0..banks {
        let bit = 1 << index;
        r.fa1r.modify(|v| v & !bit);
        if let Some(&(fr1, fr2)) = filters.get(index) {
            r.filter[index].fr1.write(fr1);
            r.filter[index].fr2.write(fr2);
            r.fa1r.modify(|v| v | bit);
        }
    }
}

/// Bank 0 a mask of 0 (everything passes), the other banks off.
fn accept_all(r: &RegisterBlock, banks: usize) {
    write_filters(r, banks, &[(0, 0)]);
}

/// Releases every frame waiting in a receive FIFO (three at most), each once
/// the hardware has taken the last release, and clears its overrun flag.
fn release_all(fifo: &Reg) {
    for _ in 0..3 {
        if fifo.read() & RFR_FMP == 0 {
            break;
        }
        fifo.write(RFR_RFOM);
        for _ in 0..MODE_CHANGE_POLLS {
            if fifo.read() & RFR_RFOM == 0 {
                break;
            }
            core::hint::spin_loop();
        }
    }
    fifo.write(RFR_FOVR);
}

fn configure(r: &RegisterBlock, config: Config) {
    // Keep the debug freeze bit (16) as it is; transmit in request order;
    // stamp frames with the bit-time counter, to put them in bus order.
    let keep = r.mcr.read() & (1 << 16);
    let nart = if config.retransmit { 0 } else { MCR_NART };
    r.mcr.write(keep | MCR_INRQ | MCR_TXFP | MCR_TTCM | nart);

    let mode = match config.mode {
        Mode::Normal => 0,
        Mode::Silent => BTR_SILM,
        Mode::Loopback => BTR_LBKM,
        Mode::SilentLoopback => BTR_SILM | BTR_LBKM,
    };
    r.btr.write(config.timing.btr() | mode);
}

/// Polls MSR until its `mask` bits are `value`.
fn wait_for(r: &RegisterBlock, mask: u32, value: u32) -> Result<(), Error> {
    for _ in 0..MODE_CHANGE_POLLS {
        if r.msr.read() & mask == value {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(Error::InitTimeout)
}

impl<C: Clock, const N: usize> ConfirmedTransmit<CanFrame> for Can<C, N> {
    type Error = Error;

    fn capacity(&self) -> usize {
        MAILBOXES
    }

    fn try_transmit(&mut self, frame: &CanFrame) -> Result<TransmitId, TryTransmitError<Error>> {
        let regs = self.regs;
        self.state.with(|inner| {
            let r = regs.get();
            let tsr = r.tsr.read();
            if inner.outstanding.is_full() || tsr & (tsr_tme(0) | tsr_tme(1) | tsr_tme(2)) == 0 {
                return Err(TryTransmitError::Full);
            }
            // CODE: the number of an empty mailbox.
            let mailbox = ((tsr >> 24) & 0b11) as u8;
            let words = frame::encode(frame);
            let tx = &r.tx[usize::from(mailbox)];
            tx.tdtr.write(words.dtr);
            tx.tdlr.write(words.dlr);
            tx.tdhr.write(words.dhr);
            let id = inner.take_id();
            inner.outstanding.push(id, mailbox);
            tx.tir.write(words.ir | IR_TXRQ);
            Ok(id)
        })
    }

    fn abort(&mut self, id: TransmitId) -> Result<(), AbortError<Error>> {
        let regs = self.regs;
        self.state.with(|inner| {
            if let Some(mailbox) = inner.outstanding.request_abort(id) {
                regs.get().tsr.write(tsr_abrq(usize::from(mailbox)));
            }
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
        let regs = self.regs;
        Ok(self.state.with(|inner| {
            inner.update_bus_state(regs.get());
            inner.events.pop()
        }))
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

/// Live acceptance filtering, exact or not at all: each [`Filter`] takes one
/// 32-bit mask filter bank, of the banks in use
/// ([`Config::with_filter_banks`]); more filters than banks is
/// [`Error::TooManyFilters`], never a merge into something broader. A frame
/// passes if it matches any filter, so with filters of one identifier kind
/// only, frames of the other kind are all rejected. Remote frames are
/// filtered like data frames.
///
/// The banks change one at a time while the channel runs, each off while
/// its values change, so the channel stays on the bus: a frame arriving
/// during the change meets some mix of the old filters and the new.
impl<C: Clock, const N: usize> Filterable for Can<C, N> {
    type Error = Error;

    fn set_filters(&mut self, filters: &[Filter]) -> Result<(), Error> {
        let r = self.registers();
        let banks = self.state.with(|inner| inner.filter_banks);
        if filters.is_empty() {
            accept_all(r, banks);
            return Ok(());
        }
        if filters.len() > banks {
            accept_all(r, banks);
            return Err(Error::TooManyFilters);
        }
        let mut values = [(0, 0); MAX_FILTER_BANKS];
        for (value, filter) in values.iter_mut().zip(filters) {
            *value = bank_values(filter);
        }
        write_filters(r, banks, &values[..filters.len()]);
        Ok(())
    }

    fn clear_filters(&mut self) -> Result<(), Error> {
        let banks = self.state.with(|inner| inner.filter_banks);
        accept_all(self.registers(), banks);
        Ok(())
    }
}

impl<C: Clock, const N: usize> BusStatus for Can<C, N> {
    type Error = Error;

    fn bus_state(&self) -> Result<BusState, Error> {
        self.status().bus_state()
    }

    fn error_counters(&self) -> Result<ErrorCounters, Error> {
        self.status().error_counters()
    }
}

/// A read-only view of a channel's error state, for code that doesn't hold
/// the channel: a USB control handler answering a request for it, say. It
/// only reads the error status register.
#[derive(Clone, Copy)]
pub struct Status {
    regs: Regs,
}

impl BusStatus for Status {
    type Error = Error;

    fn bus_state(&self) -> Result<BusState, Error> {
        Ok(state::bus_state(self.regs.get().esr.read()))
    }

    fn error_counters(&self) -> Result<ErrorCounters, Error> {
        let esr = self.regs.get().esr.read();
        #[expect(clippy::cast_possible_truncation, reason = "the counters are eight-bit fields")]
        Ok(ErrorCounters {
            transmit: (esr >> 16) as u8,
            receive: (esr >> 24) as u8,
        })
    }
}

/// Whether [`Recover::recover`] is to start recovery: the controller is
/// bus-off, and its recovery hasn't started.
const fn starts_recovery(state: BusState, recovering: bool) -> bool {
    matches!(state, BusState::BusOff) && !recovering
}

impl<C: Clock, const N: usize> Recover for Can<C, N> {
    type Error = Error;

    /// bxCAN recovers when software enters and leaves initialisation mode
    /// (with automatic bus-off management off, as here). If it isn't bus-off,
    /// or its recovery has started, this does nothing: entering
    /// initialisation again would take a controller on the bus off it, and
    /// could restart a recovery.
    fn recover(&mut self) -> Result<(), Error> {
        let r = self.registers();
        let start = self.state.with(|inner| {
            inner.update_bus_state(r);
            starts_recovery(inner.bus_state, inner.recovering)
        });
        if !start {
            return Ok(());
        }
        r.mcr.modify(|mcr| mcr | MCR_INRQ);
        wait_for(r, MSR_INAK, MSR_INAK)?;
        r.mcr.modify(|mcr| mcr & !MCR_INRQ);
        self.state.with(|inner| inner.recovering = true);
        Ok(())
    }
}

impl<C: Clock, const N: usize> Statistics for Can<C, N> {
    type Error = Error;

    fn statistics(&self) -> Result<BusStatistics, Error> {
        let counts = self.state.with(|inner| inner.counts);
        let mut statistics = BusStatistics::default();
        statistics.rx_frames = Some(counts.rx_frames);
        statistics.tx_frames = Some(counts.tx_frames);
        statistics.rx_dropped = Some(counts.rx_dropped);
        statistics.rx_overruns = Some(counts.rx_overruns);
        statistics.tx_failed = Some(counts.tx_failed);
        statistics.bus_errors = Some(counts.bus_errors);
        Ok(statistics)
    }
}

#[cfg(test)]
mod recovery_tests {
    use super::starts_recovery;
    use can_hal::BusState;

    #[test]
    fn only_a_bus_off_controller_not_yet_recovering_starts() {
        assert!(starts_recovery(BusState::BusOff, false));
        assert!(!starts_recovery(BusState::BusOff, true));
        assert!(!starts_recovery(BusState::ErrorActive, false));
        assert!(!starts_recovery(BusState::ErrorPassive, false));
    }
}
