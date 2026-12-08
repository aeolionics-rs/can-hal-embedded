// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! A [can-hal](can_hal) backend for ST's FDCAN, the cut-down Bosch `M_CAN` CAN
//! FD controller of the STM32G0, G4, L5, U5 and H5, whose message RAM has a
//! fixed layout. The full `M_CAN` (the STM32H7, Microchip's parts) has a
//! driver of its own, `can-hal-mcan`.
//!
//! The channel confirms its transmissions: it implements can-hal's
//! [`ConfirmedTransmit`] and [`ReceiveEvents`] for its frame type, chosen
//! with its [`State`]'s: [`Frame`] (the default) for classic and FD frames, or
//! [`CanFrame`] for classic frames only. A channel of `Frame`s also transmits
//! `CanFrame`s. It reports each frame [`Sent`](can_hal::Outcome::Sent) from
//! the controller's Tx event FIFO, interleaving those reports with the frames
//! received in the order they started on the bus, and [`AsyncReceiveEvents`]
//! to wait for them. It also implements
//! [`BusStatus`], [`Recover`] and [`Statistics`].
//!
//! A channel of `CanFrame`s given a data phase ([`Config::with_data`]) reads
//! a bus that also carries FD frames: it receives them, as the protocol asks,
//! and counts each as received and dropped.
//!
//! The crate drives the controller's registers itself and depends on no HAL:
//! the application enables the controller's kernel clock, sets up its pins,
//! and calls [`State::on_interrupt`] from the handler of its interrupt line 0.
//! Classic frames keep their DLC, 9 to 15 included, and received remote
//! frames carry no data.
//!
//! ```ignore
//! static STATE: State<MyClock, 32> = State::new();
//!
//! // The controller's kernel clock is on, its pins are set to FDCAN.
//! let peripheral = unsafe { Peripheral::new(0x4000_6400, 0x4000_A400) };
//! let nominal = BitTiming::solve_nominal(80_000_000, 500_000, SamplePoint::from_per_mille(875))?;
//! let data = BitTiming::solve_data(80_000_000, 2_000_000, SamplePoint::from_per_mille(800))?;
//! let mut can = Can::new(peripheral, &STATE, Config::new(nominal).with_data(data))?;
//! // Unmask FDCAN1_IT0, whose handler calls STATE.on_interrupt().
//! can.start()?;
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

use can_hal::{AbortError, AsyncReceiveEvents, BusState, BusStatistics, BusStatus, CanFrame, CanId, ConfirmedTransmit, ErrorCounters, Event, Filter, Filterable, Frame, ReceiveEvents, Recover, Statistics, TransmitId, TryTransmitError};

pub use state::State;
pub use timing::BitTiming;

use can_common::queue::Queue;
use order::{MAILBOXES, Outstanding};
use registers::{
    CCCR_BRSE, CCCR_CCE, CCCR_DAR, CCCR_FDOE, CCCR_INIT, CCCR_MON, CCCR_TEST, DBTP_TDC, ECR_RP, H1_MM_SHIFT, ILE_EINT0, IR_BO, IR_EP, IR_EW, IR_PEA, IR_PED, IR_RF0L, IR_RF0N, IR_TCF, IR_TEFN, MessageRam, PSR_ACT_MASK, PSR_BO, RegisterBlock, Regs,
    T1_EFC, TEST_LBCK, TOCC_ETOC, TOCC_TOP_SHIFT, TSCC_TSS_INTERNAL, TXFQS_TFQF, TXFQS_TFQPI_SHIFT,
};
use registers::{EFEC_FIFO0, EFT_CLASSIC, RXGFC_ANFE_REJECT, RXGFC_ANFS_REJECT, RXGFC_LSE_SHIFT, RXGFC_LSS_SHIFT, SFEC_FIFO0, SFID1_SHIFT, SFT_CLASSIC};
pub use registers::{EXTENDED_FILTERS, STANDARD_FILTERS};

pub use can_common::Clock;

/// An FDCAN controller's registers and message RAM, not yet configured.
pub struct Peripheral(Regs);

impl Peripheral {
    /// The controller whose register block is at `registers` and whose
    /// message RAM is at `message_ram`: on the STM32G4, FDCAN1's are
    /// `0x4000_6400` and `0x4000_A400`, FDCAN2's `0x4000_6800` and
    /// `0x4000_A750`, FDCAN3's `0x4000_6C00` and `0x4000_AAA0`.
    ///
    /// # Safety
    ///
    /// The addresses must be one FDCAN controller's, and nothing else may use
    /// that controller while this, or the [`Can`] made from it, exists.
    #[must_use]
    pub const unsafe fn new(registers: usize, message_ram: usize) -> Self {
        // SAFETY: passed on from the caller.
        Self(unsafe { Regs::new(registers, message_ram) })
    }
}

/// What the controller does with the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mode {
    /// Takes part in the bus.
    #[default]
    Normal,
    /// Bus monitoring: listens, and never transmits or acknowledges.
    /// Transmit requests wait.
    Silent,
    /// External loopback: receives its own frames and drives them on the bus
    /// too, but ignores the bus's acknowledgement.
    Loopback,
    /// Internal loopback: receives its own frames and neither drives the bus
    /// nor listens to it; a self-test, safe whatever the pins are wired to,
    /// and one that needs no pins at all.
    SilentLoopback,
}

/// How to set up the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The nominal bit timing, of classic frames and of FD frames' arbitration.
    pub nominal: BitTiming,
    /// The data phase's timing, for FD frames with bit-rate switching. With
    /// none, the channel sends and receives classic frames only.
    pub data: Option<BitTiming>,
    /// How many standard and extended filter elements to use, from one to
    /// [`STANDARD_FILTERS`] and [`EXTENDED_FILTERS`]; with none, all of
    /// them ([`Config::with_filter_lists`]).
    pub filter_lists: Option<(usize, usize)>,
    /// The mode.
    pub mode: Mode,
    /// Whether the controller retries a frame until it is sent (the CAN
    /// default), or tries once and gives up (single-shot).
    ///
    /// Single-shot, the channel takes the bus error interrupts whether or
    /// not it reports them, and the timeout counter: a frame that fails
    /// raises no interrupt of its own.
    pub retransmit: bool,
    /// Whether to report each bus error as an [`Event::BusError`]. Off by
    /// default: on a faulty bus there can be thousands a second. They are
    /// counted ([`Statistics`]) either way.
    pub bus_errors: bool,
    /// Whether the channel recovers from bus-off by itself: on going bus-off,
    /// the controller enters initialisation, and the channel leaves it again
    /// at once, which starts the recovery (129 runs of 11 recessive bits).
    /// Off by default: the controller stays bus-off until [`Can::recover`].
    pub auto_recover: bool,
}

impl Config {
    /// A normal classic channel with the given timing, retrying frames until
    /// sent.
    #[must_use]
    pub const fn new(nominal: BitTiming) -> Self {
        Self {
            nominal,
            data: None,
            filter_lists: None,
            mode: Mode::Normal,
            retransmit: true,
            bus_errors: false,
            auto_recover: false,
        }
    }

    /// The same, taking FD frames too, with `data` the timing of their data
    /// phase when they switch bit rate.
    #[must_use]
    pub const fn with_data(mut self, data: BitTiming) -> Self {
        self.data = Some(data);
        self
    }

    /// The same, with `standard` and `extended` filter elements in use: the
    /// live filters [`Filterable`] can set, and how many elements the
    /// controller scans per frame. Each list holds at least one, up to
    /// [`STANDARD_FILTERS`] and [`EXTENDED_FILTERS`]: a kind of identifier
    /// with no list couldn't be rejected while filters of the other kind are
    /// set.
    #[must_use]
    pub const fn with_filter_lists(mut self, standard: usize, extended: usize) -> Self {
        self.filter_lists = Some((standard, extended));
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

    /// The same, recovering from bus-off by itself or not.
    #[must_use]
    pub const fn with_auto_recover(mut self, auto_recover: bool) -> Self {
        self.auto_recover = auto_recover;
        self
    }
}

/// The errors of this backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// A bit timing outside the controller's ranges, or one that gives no bit
    /// rate.
    InvalidTiming,
    /// The controller didn't enter or leave initialisation: its kernel clock
    /// may be off.
    InitTimeout,
    /// The [`State`] already serves a channel.
    StateInUse,
    /// An FD frame, on a channel configured without a data phase.
    FdDisabled,
    /// More filters of one identifier kind than its list holds
    /// ([`Config::with_filter_lists`]): none were applied, and the channel
    /// accepts everything.
    TooManyFilters,
    /// Filter lists ([`Config::with_filter_lists`]) empty, or longer than the
    /// message RAM has room for ([`STANDARD_FILTERS`], [`EXTENDED_FILTERS`]).
    FilterListsOutOfRange,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidTiming => "bit timing out of the controller's range",
            Self::InitTimeout => "the controller didn't change mode",
            Self::StateInUse => "the state already serves a channel",
            Self::FdDisabled => "an FD frame on a classic channel",
            Self::TooManyFilters => "more filters than the filter list holds",
            Self::FilterListsOutOfRange => "filter lists empty or longer than the message RAM holds",
        })
    }
}

impl core::error::Error for Error {}

/// Polls of the control register before giving up on a mode change: far
/// longer than synchronising the two clock domains takes.
const MODE_CHANGE_POLLS: u32 = 1_000_000;

/// The FDCAN's transmitter delay compensation works with a data prescaler of
/// one or two only, which fast data phases need anyway.
const TDC_MAX_PRESCALER: u16 = 2;

/// Bit times from a bus error to the end of its error frame, and so to a
/// single-shot frame it failed being marked cancelled: up to 12 bits of error
/// flags, 8 of delimiter and 3 of intermission, with room to spare.
pub(crate) const ERROR_FRAME_BITS: u32 = 32;

/// A frame type a channel carries, by can-hal's conversions: [`Frame`],
/// classic or FD, or [`CanFrame`], classic only. A frame received that
/// doesn't convert (an FD frame, to a channel of `CanFrame`s) is dropped and
/// counted.
pub trait ChannelFrame: TryFrom<Frame> + Into<Frame> + Clone + Send + 'static {}

impl<F: TryFrom<Frame> + Into<Frame> + Clone + Send + 'static> ChannelFrame for F {}

/// An FDCAN channel with confirmed transmission, of frames `F`
/// ([`ChannelFrame`]), as its [`State`] holds them.
///
/// Its events are read with [`ReceiveEvents`], and waited for with
/// [`AsyncReceiveEvents`].
pub struct Can<C: Clock + 'static, const N: usize, F: ChannelFrame = Frame> {
    regs: Regs,
    state: &'static State<C, N, F>,
}

impl<C: Clock, const N: usize, F: ChannelFrame> Can<C, N, F> {
    /// Configures the controller and binds it to `state`, leaving it in
    /// initialisation: unmask its interrupt line 0, then [`start`](Self::start)
    /// it. Every identifier is received, into FIFO 0.
    ///
    /// Frames go on the bus in the order they are handed over (the transmit
    /// FIFO, not the identifier-ordered queue).
    ///
    /// # Errors
    ///
    /// [`Error::FilterListsOutOfRange`] for filter lists empty or longer than
    /// the message RAM's, [`Error::InitTimeout`] if the controller doesn't
    /// enter initialisation, and [`Error::StateInUse`] if `state` already
    /// serves a channel.
    #[expect(clippy::needless_pass_by_value, reason = "taking the Peripheral is what makes the channel the controller's only user")]
    pub fn new(peripheral: Peripheral, state: &'static State<C, N, F>, config: Config) -> Result<Self, Error> {
        let Peripheral(regs) = peripheral;
        let lists = filter_lists(&config)?;
        let r = regs.get();
        enter_init(r)?;
        state.with(|inner| {
            if inner.regs.is_some() {
                return Err(Error::StateInUse);
            }
            inner.regs = Some(regs);
            inner.report_bus_errors = config.bus_errors;
            inner.auto_recover = config.auto_recover;
            inner.single_shot = !config.retransmit;
            inner.filter_lists = lists;
            Ok(())
        })?;
        zero_filters(regs.ram());
        accept_all(regs.ram(), lists);
        configure(r, regs.ram(), config, lists);
        Ok(Self { regs, state })
    }

    fn registers(&self) -> &RegisterBlock {
        self.regs.get()
    }

    /// Stops the controller: cancels the transmissions outstanding, whose
    /// reports follow (`Aborted`, or `Sent` if a frame was already on its
    /// way; one that had already ended keeps its outcome), and enters
    /// initialisation, leaving the bus. [`start`](Self::start) rejoins it.
    ///
    /// # Errors
    ///
    /// [`Error::InitTimeout`] if the controller doesn't enter initialisation.
    pub fn stop(&mut self) -> Result<(), Error> {
        let regs = self.regs;
        self.state.with(|inner| {
            inner.running = false;
            // What has finished already is reported as it ended, not as
            // aborted: a single-shot frame may have failed unreported.
            inner.handle(regs, &C::now());
            for mailbox in inner.outstanding.abort_unfinished() {
                regs.get().txbcr.write(1 << mailbox);
            }
        });
        // A buffer stops pending once its frame is cancelled, or sent.
        let r = self.registers();
        for _ in 0..MODE_CHANGE_POLLS {
            if r.txbrp.read() == 0 {
                break;
            }
            core::hint::spin_loop();
        }
        enter_init(r)?;
        self.state.with(|inner| inner.handle(regs, &C::now()));
        Ok(())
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
    /// [`Error::FilterListsOutOfRange`] for filter lists empty or longer than
    /// the message RAM's, [`Error::InitTimeout`] if the controller doesn't
    /// enter initialisation.
    pub fn reconfigure(&mut self, config: Config) -> Result<(), Error> {
        let lists = filter_lists(&config)?;
        self.stop()?;
        self.set_filter_lists(lists);
        configure(self.registers(), self.regs.ram(), config, lists);
        self.state.with(|inner| {
            inner.report_bus_errors = config.bus_errors;
            inner.auto_recover = config.auto_recover;
            inner.single_shot = !config.retransmit;
            inner.watching = false;
            inner.forget_bus_state();
        });
        Ok(())
    }

    /// Sets the controller up again as [`new`](Self::new) did, stopped, with
    /// `config`, and forgets everything before: frames not finished (they
    /// are not reported) and events not taken, received frames among them.
    /// Setting it up empties the receive FIFO (setting `CCCR.CCE` resets its
    /// status) and clears the message RAM. Statistics carry on, and transmit
    /// identifiers keep counting, so none from before can match a frame sent
    /// after.
    ///
    /// Only a reset of the peripheral clears the error counters (RM0440:
    /// setting `CCCR.INIT` leaves them unchanged): for a start with nothing
    /// carried over, reset FDCAN through RCC (`FDCANRST`), its clock left on,
    /// just before calling this.
    ///
    /// # Errors
    ///
    /// [`Error::FilterListsOutOfRange`] for filter lists empty or longer than
    /// the message RAM's, [`Error::InitTimeout`] if the controller doesn't
    /// enter initialisation.
    pub fn reinitialize(&mut self, config: Config) -> Result<(), Error> {
        let lists = filter_lists(&config)?;
        let r = self.registers();
        r.ie.write(0);
        enter_init(r)?;
        self.state.with(|inner| {
            inner.events = Queue::new();
            inner.outstanding = Outstanding::new();
            inner.running = false;
            inner.report_bus_errors = config.bus_errors;
            inner.auto_recover = config.auto_recover;
            inner.single_shot = !config.retransmit;
            inner.watching = false;
            inner.forget_bus_state();
        });
        self.set_filter_lists(lists);
        configure(r, self.regs.ram(), config, lists);
        Ok(())
    }

    /// Records the filter list lengths for a configuration: the filters set
    /// stay if the lengths don't change, and are cleared (everything
    /// accepted) if they do.
    fn set_filter_lists(&self, lists: (usize, usize)) {
        let ram = self.regs.ram();
        self.state.with(|inner| {
            if inner.filter_lists != lists {
                inner.filter_lists = lists;
                accept_all(ram, lists);
            }
        });
    }

    /// Leaves initialisation. The controller joins the bus once it has seen
    /// it idle (11 recessive bits); in internal loopback, at once.
    ///
    /// # Errors
    ///
    /// [`Error::InitTimeout`] if the controller doesn't leave initialisation.
    pub fn start(&mut self) -> Result<(), Error> {
        leave_init(self.registers())?;
        self.state.with(|inner| inner.running = true);
        Ok(())
    }

    /// Starts the controller's recovery from bus-off, and returns without
    /// waiting for it to finish: it rejoins the bus after 129 runs of 11
    /// recessive bits, reported as a change of bus state.
    ///
    /// Going bus-off puts the controller in initialisation; leaving it starts
    /// recovery. If the controller isn't bus-off, or has left initialisation
    /// (its recovery is under way, as it is at once with
    /// [`Config::auto_recover`]), this does nothing. A channel stopped while
    /// bus-off is in initialisation too, and this starts it.
    ///
    /// # Errors
    ///
    /// [`Error::InitTimeout`] if the controller doesn't leave initialisation.
    pub fn recover(&mut self) -> Result<(), Error> {
        let r = self.registers();
        let psr = self.state.with(|inner| inner.update_bus_state(r));
        if !starts_recovery(psr, r.cccr.read()) {
            return Ok(());
        }
        leave_init(r)?;
        self.state.with(|inner| inner.running = true);
        Ok(())
    }

    /// A read-only view of the channel's error state, to read it without
    /// the channel.
    #[must_use]
    pub const fn status(&self) -> Status<C, N, F> {
        Status { regs: self.regs, state: self.state }
    }

    /// Whether the controller has joined the bus since [`start`](Self::start):
    /// it is out of initialisation and no longer synchronising.
    #[must_use]
    pub fn is_synchronized(&self) -> bool {
        let regs = self.regs;
        regs.get().cccr.read() & CCCR_INIT == 0 && self.state.with(|inner| inner.update_bus_state(regs.get())) & PSR_ACT_MASK != 0
    }
}

/// Sets CCCR.INIT and waits for it to take.
fn enter_init(r: &RegisterBlock) -> Result<(), Error> {
    r.cccr.modify(|cccr| cccr | CCCR_INIT);
    wait_for_init(r, CCCR_INIT)
}

/// Clears CCCR.CCE then CCCR.INIT, and waits for it to take.
fn leave_init(r: &RegisterBlock) -> Result<(), Error> {
    r.cccr.modify(|cccr| cccr & !CCCR_CCE);
    r.cccr.modify(|cccr| cccr & !CCCR_INIT);
    wait_for_init(r, 0)
}

/// Polls CCCR until its INIT bit is `value`.
fn wait_for_init(r: &RegisterBlock, value: u32) -> Result<(), Error> {
    for _ in 0..MODE_CHANGE_POLLS {
        if r.cccr.read() & CCCR_INIT == value {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(Error::InitTimeout)
}

/// The interrupts the channel uses: Tx events, frames received, overruns,
/// cancellations finished, error warning, error passive and bus-off changes,
/// and each bus error, counted whether or not it is reported (and watched
/// for when frames are single-shot: see
/// [`Inner::watch_failures`](state::Inner::watch_failures)). The timeout
/// counter's is enabled only while it is needed.
const INTERRUPTS: u32 = IR_TEFN | IR_RF0N | IR_RF0L | IR_TCF | IR_EW | IR_EP | IR_BO | IR_PEA | IR_PED;

/// The filter list lengths `config` asks for, each checked to be at least
/// one and to fit the RAM.
fn filter_lists(config: &Config) -> Result<(usize, usize), Error> {
    let lists = config.filter_lists.unwrap_or((STANDARD_FILTERS, EXTENDED_FILTERS));
    if !(1..=STANDARD_FILTERS).contains(&lists.0) || !(1..=EXTENDED_FILTERS).contains(&lists.1) {
        return Err(Error::FilterListsOutOfRange);
    }
    Ok(lists)
}

/// Writes `config` to the controller, which must be in initialisation, and
/// clears its message RAM.
fn configure(r: &RegisterBlock, ram: &MessageRam, config: Config, lists: (usize, usize)) {
    r.cccr.modify(|cccr| cccr | CCCR_CCE);
    clear(ram);

    let fd = if config.data.is_some() { CCCR_FDOE | CCCR_BRSE } else { 0 };
    let dar = if config.retransmit { 0 } else { CCCR_DAR };
    let (mode, test) = match config.mode {
        Mode::Normal => (0, 0),
        Mode::Silent => (CCCR_MON, 0),
        Mode::Loopback => (CCCR_TEST, TEST_LBCK),
        Mode::SilentLoopback => (CCCR_TEST | CCCR_MON, TEST_LBCK),
    };
    r.cccr.write(CCCR_INIT | CCCR_CCE | fd | dar | mode);
    r.test.write(test);

    r.nbtp.write(config.nominal.nbtp());
    // The data phase, with transmitter delay compensation when it is fast
    // enough to need it: the secondary sample point is then the data sample
    // point after the measured delay.
    if let Some(data) = config.data {
        if data.prescaler() <= TDC_MAX_PRESCALER {
            r.tdcr.write((data.sample_offset() & 0x7F) << 8);
            r.dbtp.write(data.dbtp() | DBTP_TDC);
        } else {
            r.tdcr.write(0);
            r.dbtp.write(data.dbtp());
        }
    }

    // The filter lists at the lengths configured, frames matching none
    // rejected: with no filters set, each list's first element accepts
    // everything (see `accept_all`), so changing them never needs
    // initialisation. Both lists have at least one element (see
    // `filter_lists`), so neither kind goes unfiltered. FIFO 0 keeps the
    // oldest when full.
    #[expect(clippy::cast_possible_truncation, reason = "at most 28")]
    let (standard, extended) = (lists.0 as u32, lists.1 as u32);
    r.rxgfc.write((standard << RXGFC_LSS_SHIFT) | (extended << RXGFC_LSE_SHIFT) | RXGFC_ANFS_REJECT | RXGFC_ANFE_REJECT);
    // Stamps count bit times, and so does the timeout counter, which
    // single-shot frames need.
    r.tscc.write(TSCC_TSS_INTERNAL);
    r.tocc.write(if config.retransmit { 0 } else { (ERROR_FRAME_BITS << TOCC_TOP_SHIFT) | TOCC_ETOC });
    // The transmit FIFO, in hand-over order.
    r.txbc.write(0);

    r.ie.write(INTERRUPTS);
    r.ils.write(0);
    r.ile.write(ILE_EINT0);
    r.txbtie.write(0);
    r.txbcie.write((1 << MAILBOXES) - 1);
    r.ir.write(u32::MAX);
}

/// Zeroes the filter lists, whose contents are undefined after power-on.
fn zero_filters(ram: &MessageRam) {
    for word in ram.standard_filters.iter().chain(&ram.extended_filters) {
        word.write(0);
    }
}

/// A standard filter element storing frames that match in FIFO 0.
fn standard_element(id: u16, mask: u32) -> u32 {
    SFT_CLASSIC | SFEC_FIFO0 | (u32::from(id & 0x7FF) << SFID1_SHIFT) | (mask & 0x7FF)
}

/// Writes the filter lists, `lists` long: `filters` in order, the rest
/// disabled.
fn write_filters(ram: &MessageRam, lists: (usize, usize), filters: &[Filter]) {
    let mut standard = filters.iter().filter_map(|f| match f.id {
        CanId::Standard(id) => Some(standard_element(id, f.mask)),
        CanId::Extended(_) => None,
    });
    for word in ram.standard_filters.iter().take(lists.0) {
        word.write(standard.next().unwrap_or(0));
    }
    let mut extended = filters.iter().filter_map(|f| match f.id {
        CanId::Extended(id) => Some((EFEC_FIFO0 | (id & 0x1FFF_FFFF), EFT_CLASSIC | (f.mask & 0x1FFF_FFFF))),
        CanId::Standard(_) => None,
    });
    for element in ram.extended_filters.chunks(2).take(lists.1) {
        let (f0, f1) = extended.next().unwrap_or((0, 0));
        // The element's enable (EFEC) last on, first off.
        element[0].write(0);
        element[1].write(f1);
        element[0].write(f0);
    }
}

/// Filter lists that accept every frame: each list's first element matches
/// everything (a mask of 0), the rest are disabled.
fn accept_all(ram: &MessageRam, lists: (usize, usize)) {
    write_filters(ram, lists, &[Filter::new(CanId::Standard(0), 0), Filter::new(CanId::Extended(0), 0)]);
}

/// Zeroes the message RAM's frame sections, whose contents are undefined
/// after power-on; the filter lists stay as set.
fn clear(ram: &MessageRam) {
    for element in ram.rx_fifo.iter().flatten().chain(&ram.tx_buffers) {
        for word in element.header.iter().chain(&element.data) {
            word.write(0);
        }
    }
    for word in ram.tx_events.iter().flatten() {
        word.write(0);
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> Can<C, N, F> {
    /// Hands `frame` to the controller: [`ConfirmedTransmit::try_transmit`]
    /// for either frame type.
    fn transmit(&mut self, frame: &Frame) -> Result<TransmitId, TryTransmitError<Error>> {
        let regs = self.regs;
        let r = regs.get();
        if matches!(frame, Frame::Fd(_)) && r.cccr.read() & CCCR_FDOE == 0 {
            return Err(TryTransmitError::Backend(Error::FdDisabled));
        }
        let now = C::now();
        self.state.with(|inner| {
            // Take in what has finished, so that a buffer the controller has
            // freed has no transmission left unfinished in it. One that
            // finishes after `handle` reads the buffers' state and before
            // TXFQS is read, a cancellation say, is still unfinished here:
            // requesting a transmission in its buffer would reset its flags,
            // and the next to finish there would be taken for it. So a buffer
            // is used only once nothing unfinished is left in it, handling
            // again until then. Each pass takes in what had finished, and
            // only a buffer still pending can finish meanwhile.
            let mut chosen = None;
            for _ in 0..=MAILBOXES {
                inner.handle(regs, &now);
                let txfqs = r.txfqs.read();
                if inner.outstanding.is_full() || txfqs & TXFQS_TFQF != 0 {
                    return Err(TryTransmitError::Full);
                }
                let mailbox = ((txfqs >> TXFQS_TFQPI_SHIFT) & 0b11) as u8;
                if !inner.outstanding.unfinished().any(|unfinished| unfinished == mailbox) {
                    chosen = Some(mailbox);
                    break;
                }
            }
            let Some(mailbox) = chosen else {
                return Err(TryTransmitError::Full);
            };
            let mut element = frame::encode(frame);
            element.h1 |= T1_EFC | (u32::from(mailbox) << H1_MM_SHIFT);
            state::write_element(&regs.ram().tx_buffers[usize::from(mailbox)], &element);
            let id = inner.take_id();
            inner.outstanding.push(id, mailbox);
            r.txbar.write(1 << mailbox);
            Ok(id)
        })
    }

    /// Asks the controller to cancel transmission `id`:
    /// [`ConfirmedTransmit::abort`] for either frame type.
    fn cancel(&mut self, id: TransmitId) {
        let regs = self.regs;
        self.state.with(|inner| {
            if let Some(mailbox) = inner.outstanding.request_abort(id) {
                regs.get().txbcr.write(1 << mailbox);
            }
        });
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> ConfirmedTransmit<F> for Can<C, N, F> {
    type Error = Error;

    fn capacity(&self) -> usize {
        MAILBOXES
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
        MAILBOXES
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
        let regs = self.regs;
        Ok(self.state.with(|inner| {
            let _ = inner.update_bus_state(regs.get());
            inner.events.pop()
        }))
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
    /// Looks at the bus state as [`try_receive_event`](ReceiveEvents::try_receive_event)
    /// does, so a change of it is an event to wait for; the interrupt handler
    /// wakes the wait.
    ///
    /// # Errors
    ///
    /// Never.
    fn wait_event(&mut self) -> impl Future<Output = Result<(), Error>> + Send {
        let (regs, state) = (self.regs, self.state);
        poll_fn(move |cx| {
            // The check and the waker in one critical section, which the
            // interrupt handler's push can't come between.
            state.with(|inner| {
                let _ = inner.update_bus_state(regs.get());
                if inner.events.is_empty() {
                    inner.waker = Some(cx.waker().clone());
                    Poll::Pending
                } else {
                    Poll::Ready(Ok(()))
                }
            })
        })
    }
}

/// Live acceptance filtering, exact or not at all: each [`Filter`] becomes
/// one classic (identifier and mask) filter element, up to the list lengths
/// configured ([`Config::with_filter_lists`]; by default all 28 standard and
/// 8 extended); more of a kind is [`Error::TooManyFilters`], never a merge
/// into something broader. A frame passes if it matches any filter, so with
/// filters of one kind only, frames of the other kind are all rejected.
/// Remote frames are filtered like data frames, FD frames like classic ones.
///
/// The lists change in message RAM while the channel runs, so the channel
/// stays on the bus: frames arriving during the change meet the old filters
/// or the new. The list lengths themselves are set at configuration.
impl<C: Clock, const N: usize, F: ChannelFrame> Filterable for Can<C, N, F> {
    type Error = Error;

    fn set_filters(&mut self, filters: &[Filter]) -> Result<(), Error> {
        let ram = self.regs.ram();
        let lists = self.state.with(|inner| inner.filter_lists);
        let standard = filters.iter().filter(|f| matches!(f.id, CanId::Standard(_))).count();
        if filters.is_empty() {
            accept_all(ram, lists);
        } else if standard > lists.0 || filters.len() - standard > lists.1 {
            accept_all(ram, lists);
            return Err(Error::TooManyFilters);
        } else {
            write_filters(ram, lists, filters);
        }
        Ok(())
    }

    fn clear_filters(&mut self) -> Result<(), Error> {
        let lists = self.state.with(|inner| inner.filter_lists);
        accept_all(self.regs.ram(), lists);
        Ok(())
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> BusStatus for Can<C, N, F> {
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
/// reads the protocol status through the channel's state, so that a bus
/// error the read clears is still reported.
pub struct Status<C: Clock + 'static, const N: usize, F: ChannelFrame = Frame> {
    regs: Regs,
    state: &'static State<C, N, F>,
}

impl<C: Clock, const N: usize, F: ChannelFrame> Clone for Status<C, N, F> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> Copy for Status<C, N, F> {}

impl<C: Clock, const N: usize, F: ChannelFrame> BusStatus for Status<C, N, F> {
    type Error = Error;

    fn bus_state(&self) -> Result<BusState, Error> {
        let regs = self.regs;
        Ok(self.state.with(|inner| {
            let _ = inner.update_bus_state(regs.get());
            inner.bus_state
        }))
    }

    /// The receive counter is 128 while the controller is receive error
    /// passive: REC holds only seven bits (to 127), and ECR.RP says it has
    /// reached 128 (RM0440), as a passive receiver's counter does.
    fn error_counters(&self) -> Result<ErrorCounters, Error> {
        let ecr = self.regs.get().ecr.read();
        #[expect(clippy::cast_possible_truncation, reason = "the counters are seven- and eight-bit fields")]
        Ok(ErrorCounters {
            transmit: ecr as u8,
            receive: if ecr & ECR_RP != 0 { 128 } else { ((ecr >> 8) & 0x7F) as u8 },
        })
    }
}

/// Whether [`Can::recover`] is to start recovery, by the protocol status
/// and the CC control register: the controller is bus-off, and still in the
/// initialisation going bus-off put it in.
pub(crate) const fn starts_recovery(psr: u32, cccr: u32) -> bool {
    psr & PSR_BO != 0 && cccr & CCCR_INIT != 0
}

impl<C: Clock, const N: usize, F: ChannelFrame> Recover for Can<C, N, F> {
    type Error = Error;

    /// As [`Can::recover`].
    fn recover(&mut self) -> Result<(), Error> {
        Can::recover(self)
    }
}

impl<C: Clock, const N: usize, F: ChannelFrame> Statistics for Can<C, N, F> {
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
    use crate::registers::{CCCR_INIT, PSR_BO};

    #[test]
    fn only_a_bus_off_controller_still_in_initialisation_starts() {
        assert!(starts_recovery(PSR_BO, CCCR_INIT));
        // Recovering: initialisation left.
        assert!(!starts_recovery(PSR_BO, 0));
        // Not bus-off, whether on the bus or stopped.
        assert!(!starts_recovery(0, 0));
        assert!(!starts_recovery(0, CCCR_INIT));
    }
}
