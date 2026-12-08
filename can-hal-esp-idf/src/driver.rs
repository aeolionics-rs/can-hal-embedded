// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The controller, on ESP-IDF's `twai_node_*` API (ESP-IDF 5.5 and later). Unlike the legacy
//! driver's, it supports CAN FD on the chips that have it.
//!
//! Received frames, and word of each transmission finished, come through one queue, filled by
//! interrupt handlers in IRAM, so one thread can both receive and send without contending with
//! another for the controller: it waits in [`Twai::recv`], and hands frames over in
//! [`Twai::send`], each into a transmit slot of its own until the controller is done with it.
//! [`ConfirmedChannel`](crate::ConfirmedChannel) keeps the slots for it.
//!
//! The queue always keeps room for word of every transmission handed over: a frame received, a
//! wake or a change of error state goes in only if there is room besides, and a frame received
//! is dropped and counted rather than take it; a frame is refused rather than handed over
//! without it. So each frame handed over gets its one word, even on a busy bus; a frame the
//! controller still has when it is stopped is told of then ([`Received::Abandoned`]), and one an
//! ESP32-S3 cancels on going bus-off, of which ESP-IDF's driver says nothing, as it goes
//! ([`Received::Cancelled`]).

use core::ffi::c_void;
use core::ops::{Deref, DerefMut};
use core::ptr::{self, NonNull};
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Duration;

use esp_idf_svc::hal::delay::TickType;
use esp_idf_svc::hal::gpio::{InputPin, OutputPin};
use esp_idf_svc::hal::task::queue::Queue;
use esp_idf_svc::sys::{
    BaseType_t, ESP_ERR_INVALID_STATE, ESP_ERR_TIMEOUT, ESP_OK, EspError, MALLOC_CAP_8BIT, MALLOC_CAP_INTERNAL, esp, esp_timer_get_time, heap_caps_aligned_alloc, heap_caps_free, twai_error_event_data_t, twai_error_state_t,
    twai_error_state_t_TWAI_ERROR_ACTIVE, twai_error_state_t_TWAI_ERROR_BUS_OFF, twai_event_callbacks_t, twai_frame_t, twai_mask_filter_config_t, twai_new_node_onchip, twai_node_config_mask_filter, twai_node_delete, twai_node_disable,
    twai_node_enable, twai_node_get_info, twai_node_handle_t, twai_node_receive_from_isr, twai_node_reconfig_timing, twai_node_record_t, twai_node_recover, twai_node_register_event_callbacks, twai_node_status_t, twai_node_transmit,
    twai_onchip_node_config_t, twai_rx_done_event_data_t, twai_state_change_event_data_t, twai_tx_done_event_data_t, xQueueGenericSendFromISR,
};

use can_hal::{BusErrorKind, CanId, Filter};

use crate::frame::{FD_BRS, FD_ESI, Frame, Kind, MAX_DATA_LEN, fd_dlc_to_len};
use crate::{chip, timing};

/// Retransmit until the frame goes out, as CAN controllers do. On the ESP32-S3 the driver (ESP-IDF's
/// TWAI HAL v1) sends a frame once, in single-shot mode, for any limit but -1: a frame that loses
/// arbitration to another device's is dropped. Alone on the bus, a frame nobody acknowledges is
/// retransmitted until somebody does.
const TX_RETRIES: i8 = -1;
/// The ids of the markers put in the receive queue, wider than any CAN id, so never a frame's: the
/// one that only rouses the reader ([`Twai::wake`]'s and the state-change interrupt's; which it
/// was is in `Shared::woken` and `Shared::state_changed`), and the transmit-done interrupt's (with
/// the time, in `dlc` how the transmission ended, and in `data[0]` which slot it was), and the
/// bus-error interrupt's (in `dlc` the error's kind, as [`BUS_ERROR_BIT`] and the others).
const WAKE_ID: u32 = u32::MAX;
const TX_DONE_ID: u32 = u32::MAX - 1;
const BUS_ERROR_ID: u32 = u32::MAX - 2;
/// A bus error's kind, in a bus-error marker's `dlc`: the bit of the driver's error flags
/// (`twai_error_flags_t`) that says it.
const BUS_ERROR_BIT: u8 = 1;
const BUS_ERROR_FORM: u8 = 2;
const BUS_ERROR_STUFF: u8 = 3;
const BUS_ERROR_ACK: u8 = 4;
/// Places a bus-error marker leaves free in the receive queue: bus errors are left out before
/// frames are.
const BUS_ERROR_MARGIN: usize = 4;
/// How a transmission ended, in a transmit-done marker's `dlc`: without success, with, abandoned
/// by a stop, or cancelled by going bus-off.
const TX_FAILED: u8 = 0;
const TX_SENT: u8 = 1;
const TX_ABANDONED: u8 = 2;
const TX_CANCELLED: u8 = 3;
/// Frames the controller is given at once: the driver's transmit queue is this deep, and each
/// needs a slot of its own until it is sent. One slot left the controller idle between frames for
/// the interrupt, queue and thread round trip, about a third of a frame's time.
pub const TX_SLOTS: usize = 4;

/// How the controller takes part in the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Sending, receiving and acknowledging.
    Normal,
    /// Receiving only: it neither acknowledges nor sends.
    ListenOnly,
    /// Self-test: it receives what it sends, and needs no acknowledgement. It still drives the bus.
    Loopback,
}

/// Acceptance filters the controller holds: the chip's mask filters (one on the ESP32-S3, three
/// on the ESP32-S31's TWAI-FD).
pub const FILTERS: usize = esp_idf_svc::sys::SOC_TWAI_MASK_FILTER_NUM as usize;

/// More filters than the controller holds ([`FILTERS`]): none are taken, never a merge into
/// something broader.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TooManyFilters {
    /// How many were given.
    pub given: usize,
}

impl core::fmt::Display for TooManyFilters {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{} acceptance filters, more than the controller's {FILTERS}", self.given)
    }
}

impl core::error::Error for TooManyFilters {}

/// A filter set: each filter's identifier and mask, in the controller's mask filters in order.
/// All `None`, the controller accepts everything.
type Filters = [Option<(CanId, u32)>; FILTERS];

/// `filters` as a set the controller holds exactly, one each.
fn filter_set(filters: &[Filter]) -> Result<Filters, TooManyFilters> {
    if filters.len() > FILTERS {
        return Err(TooManyFilters { given: filters.len() });
    }
    let mut set = [None; FILTERS];
    for (slot, filter) in set.iter_mut().zip(filters) {
        *slot = Some((filter.id, filter.mask));
    }
    Ok(set)
}

/// How the controller is set up, for [`Twai::new`] and [`Twai::reconfigure`]; its pins are given
/// to [`Twai::new`].
///
/// Acceptance filters belong here, as the TWAI takes them only while it is stopped: there is no
/// live [`Filterable`](can_hal::Filterable). A frame passes if it matches any filter; with none,
/// everything passes.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// The bitrate, in bits a second. The timing is can-common's solver's at ESP-IDF's sample
    /// points, or ESP-IDF's own for a bitrate the controller can't run exactly.
    pub bitrate: u32,
    pub mode: Mode,
    /// How many received frames (and transmit-done markers) wait for the reader; each takes about
    /// 90 bytes of internal RAM. Make it long enough for the longest the reader may be away, at
    /// the bus's full load: a 250 kbit/s bus carries about 2,000 frames a second. More than
    /// [`TX_SLOTS`], as that much is kept for word of the frames handed over. Only
    /// [`Twai::new`] takes it: the queue keeps its length for the controller's life.
    pub rx_queue_len: usize,
    /// Whether each bus error is reported, as [`Received::BusError`] (and so by the confirmed
    /// channel as can-hal's `Event::BusError`). Off by default: on a faulty bus there can be
    /// thousands a second. They are counted either way.
    pub bus_errors: bool,
    /// Whether the controller recovers from bus-off by itself. ESP-IDF's `twai_node_recover`
    /// can't be called from the interrupt (it isn't in IRAM), so the recovery starts when the
    /// change to bus-off is read: by [`Twai::state_change`], which the confirmed channel calls as
    /// it reads its events. Off by default: the controller stays bus-off until
    /// [`Twai::recover`].
    pub auto_recover: bool,
    filters: Filters,
}

impl Config {
    /// `bitrate` in normal mode, with 64 frames' room for the reader (30 ms at full load at
    /// 250 kbit/s), bus errors not reported, and no filters.
    #[must_use]
    pub const fn new(bitrate: u32) -> Self {
        Config {
            bitrate,
            mode: Mode::Normal,
            rx_queue_len: 64,
            bus_errors: false,
            auto_recover: false,
            filters: [None; FILTERS],
        }
    }

    /// The same, in `mode`.
    #[must_use]
    pub const fn with_mode(mut self, mode: Mode) -> Self {
        self.mode = mode;
        self
    }

    /// The same, with room for `len` frames waiting for the reader.
    #[must_use]
    pub const fn with_rx_queue_len(mut self, len: usize) -> Self {
        self.rx_queue_len = len;
        self
    }

    /// The same, with `filters`: each an identifier and mask (standard or extended), in one of
    /// the controller's mask filters, exactly.
    ///
    /// # Errors
    ///
    /// [`TooManyFilters`] if there are more than [`FILTERS`].
    pub fn with_filters(mut self, filters: &[Filter]) -> Result<Self, TooManyFilters> {
        self.filters = filter_set(filters)?;
        Ok(self)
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

/// Error state of the controller, from its error counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Active,
    Warning,
    Passive,
    BusOff,
}

impl From<twai_error_state_t> for State {
    fn from(state: twai_error_state_t) -> Self {
        use esp_idf_svc::sys::{twai_error_state_t_TWAI_ERROR_ACTIVE as ACTIVE, twai_error_state_t_TWAI_ERROR_PASSIVE as PASSIVE, twai_error_state_t_TWAI_ERROR_WARNING as WARNING};
        match state {
            ACTIVE => State::Active,
            WARNING => State::Warning,
            PASSIVE => State::Passive,
            _ => State::BusOff,
        }
    }
}

/// What the reader gets from the receive queue.
#[derive(Clone, Copy, Debug)]
pub enum Received {
    /// A frame, received at `at_us`, in microseconds since boot (`esp_timer`): taken in the interrupt
    /// handler on an ESP32-S3, and on an ESP32-S31 by the controller, at the frame's end, on a timer the
    /// driver starts from `esp_timer`.
    Frame { frame: Frame, at_us: u64 },
    /// The controller finished the transmission from `slot` at `at_us`, with or without success.
    /// Without, the frame is still in the slot: [`Twai::retry`] sends it again.
    TxDone { at_us: u64, ok: bool, slot: usize },
    /// The controller was stopped with the frame from `slot` not finished: it may have gone. The
    /// slot is free.
    Abandoned { slot: usize },
    /// The controller went bus-off with the frame from `slot` in its buffer, which cancels it: it
    /// didn't go (the error that took the controller off the bus was in it). The slot is free. Only
    /// an ESP32-S3's: the FD controller reports such a frame finished without success, as
    /// [`TxDone`](Self::TxDone).
    Cancelled { slot: usize },
    /// A bus error the driver reported, when they are asked for ([`Config::bus_errors`]). Left
    /// out, though counted, when the queue is close to full.
    BusError(BusErrorKind),
}

/// The controller's configuration, state and counts since it was created. Only the driver makes
/// one ([`Twai::status`]), and it may gain fields.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Status {
    /// Whether it is started. Its bitrate and mode are those it last started with, 0 and normal if
    /// it never has: not those of a [`reconfigure`](Twai::reconfigure) since.
    pub running: bool,
    pub bitrate: u32,
    pub mode: Mode,
    /// Its error state and its transmit and receive error counters, if the driver could say.
    pub state: Option<State>,
    pub error_counters: Option<(u32, u32)>,
    pub rx_frames: u64,
    /// Frames handed to the driver, and of those, the ones it finished with success.
    pub tx_frames: u64,
    pub tx_sent: u64,
    /// Received frames dropped, the queue full or the controller's FIFO overrun.
    pub dropped: u64,
    /// Transmissions the driver finished without success.
    pub tx_failed: u64,
    /// Bus errors as the driver counts them, arbitration lost among them.
    pub bus_errors: Option<u64>,
    /// The driver's error events by kind.
    pub arbitration_lost: u64,
    pub bit: u64,
    pub form: u64,
    pub stuff: u64,
    pub ack: u64,
    /// Bus errors the driver flags as none of those: a CRC error, and on an ESP32-S3, an error of
    /// its controller's "other" kind outside the acknowledgement slot. With `bit`, `form`, `stuff`
    /// and `ack`, the bus errors, arbitration lost not among them.
    pub other: u64,
    /// Receive FIFO overruns, and how deep the FIFO was at each frame read (1 to 4, and 5 or
    /// more).
    pub overruns: u64,
    pub fifo_depths: [u64; 5],
}

impl Status {
    /// The bus errors by kind, added up: `bit`, `form`, `stuff`, `ack` and `other`, arbitration lost
    /// not among them, as can-hal's [`BusStatistics::bus_errors`](can_hal::BusStatistics).
    #[must_use]
    pub const fn bus_error_total(&self) -> u64 {
        self.bit + self.form + self.stuff + self.ack + self.other
    }
}

/// A received frame as copied out of the interrupt handler.
#[derive(Clone, Copy)]
struct RxFrame {
    id: u32,
    dlc: u8,
    ext: bool,
    rtr: bool,
    fd: bool,
    fd_flags: u8,
    /// Microseconds since boot.
    ts: u64,
    data: [u8; MAX_DATA_LEN],
}

/// A value in internal RAM, where the interrupt handlers can reach it while the flash cache is
/// off, as it is while flash is written. On a chip with PSRAM a `Box` could put it there
/// (`CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL`), behind the same cache.
struct Internal<T>(NonNull<T>);

impl<T> Internal<T> {
    fn new(value: T) -> Self {
        // SAFETY: a fresh allocation, sized and aligned for a T, which is moved in before use.
        let ptr = unsafe { heap_caps_aligned_alloc(align_of::<T>(), size_of::<T>(), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) };
        let ptr = NonNull::new(ptr.cast::<T>()).expect("internal RAM for the CAN driver's state");
        unsafe { ptr.as_ptr().write(value) };
        Self(ptr)
    }

    fn as_ptr(&self) -> *const T {
        self.0.as_ptr()
    }
}

impl<T> Deref for Internal<T> {
    type Target = T;

    fn deref(&self) -> &T {
        // SAFETY: valid and owned until dropped.
        unsafe { self.0.as_ref() }
    }
}

impl<T> DerefMut for Internal<T> {
    fn deref_mut(&mut self) -> &mut T {
        // SAFETY: valid and owned until dropped.
        unsafe { self.0.as_mut() }
    }
}

impl<T> Drop for Internal<T> {
    fn drop(&mut self) {
        // SAFETY: allocated and initialized in `new`, and not used again.
        unsafe {
            ptr::drop_in_place(self.0.as_ptr());
            heap_caps_free(self.0.as_ptr().cast());
        }
    }
}

/// State shared with the interrupt handlers, in internal RAM.
struct Shared {
    rx: Queue<RxFrame>,
    /// Places in `rx` nobody has taken: its length less what is in it and the word owed of each
    /// frame handed over ([`Shared::take_room`]).
    room: AtomicUsize,
    rx_frames: AtomicU32,
    /// Frames handed to the driver, and those it finished with success.
    tx_frames: AtomicU32,
    tx_sent: AtomicU32,
    /// Frames dropped because the queue was full or the controller's FIFO overran: since last
    /// taken, and since it was created.
    dropped: AtomicU32,
    dropped_total: AtomicU32,
    tx_failed: AtomicU32,
    /// The transmit slots: where they are (for the interrupt to tell which finished), which hold a
    /// frame the driver has, which hold one it finished without success, to be sent again, and
    /// which are owed word of their frame, with room for it kept in `rx`.
    slots: AtomicUsize,
    slot_busy: [AtomicBool; TX_SLOTS],
    slot_failed: [AtomicBool; TX_SLOTS],
    slot_owed: [AtomicBool; TX_SLOTS],
    /// When each slot's frame was handed over, in frames handed over, and how many have been: so
    /// that a stop tells of the frames it abandons in that order, and going bus-off finds the frame
    /// in the controller's buffer, the oldest owed word. A slot's is set before it is owed.
    handed: [AtomicU32; TX_SLOTS],
    handed_count: AtomicU32,
    /// The driver's error events by kind, to set beside `tx_failed`: a transmission the driver
    /// gives up on should show up as one of them.
    arb_lost: AtomicU32,
    bit_err: AtomicU32,
    form_err: AtomicU32,
    stuff_err: AtomicU32,
    ack_err: AtomicU32,
    /// Bus errors flagged as none of those kinds.
    other_err: AtomicU32,
    /// Whether bus errors are put in the queue too ([`Config::bus_errors`]), as of the last start.
    report_bus_errors: AtomicBool,
    /// Whether reading a change to bus-off starts recovery ([`Config::auto_recover`]), as of the
    /// last start.
    auto_recover: AtomicBool,
    overruns: AtomicU32,
    fifo_depths: [AtomicU32; 5],
    state: AtomicU32,
    state_changed: AtomicBool,
    /// Another thread has woken the reader ([`Twai::wake`]) since it last looked
    /// ([`Twai::take_wake`]). A flag beside the marker, so that a reader that takes the marker
    /// without waiting leaves the wake for the next wait.
    woken: AtomicBool,
    /// Recovery from bus-off was started, and the controller is still bus-off, as it reads
    /// throughout the recovery: so that [`Twai::recover`] doesn't start it again.
    recovering: AtomicBool,
}

/// A frame being transmitted. The driver reads it until transmission completes, from its
/// interrupt handler too, so the slots live as long as the controller, in internal RAM. `frame`
/// first, so that the driver's pointer to it is the slot's address.
#[repr(C)]
struct TxSlot {
    frame: twai_frame_t,
    data: [u8; MAX_DATA_LEN],
}

/// The node, if the controller is started, and what is only touched with it held: transmitting and
/// replacing the node are serialized.
struct Node {
    handle: Option<twai_node_handle_t>,
    /// The configuration the next start takes.
    config: Config,
    /// The configuration it last started with, if it has.
    ran: Option<Config>,
    tx: Internal<[TxSlot; TX_SLOTS]>,
}

// SAFETY: the handle is used only under the mutex, and each slot's `frame.buffer` only ever points
// into its own `data`.
unsafe impl Send for Node {}

/// What [`Twai::take`] found.
pub(crate) enum Taken {
    /// Nothing to return, but the reader looks round: a wake ([`Twai::take_wake`]), a change of
    /// error state ([`Twai::state_change`]), or a frame this crate can't hold.
    Look,
    Received(Received),
}

/// The on-chip CAN controller, stopped until [`start`](Self::start)ed. Its queue is there from the
/// first, so a thread can sleep on it, and be woken ([`wake`](Self::wake)), before it starts the
/// controller.
pub struct Twai {
    tx_gpio: i32,
    rx_gpio: i32,
    /// Outlives every node, which hands it to the interrupt handlers.
    shared: Internal<Shared>,
    node: Mutex<Node>,
}

// SAFETY: `shared` is atomics and a FreeRTOS queue; the node is behind a mutex.
unsafe impl Send for Twai {}
unsafe impl Sync for Twai {}

impl Twai {
    /// The controller on the pins driving the transceiver's TXD and reading its RXD, set up with
    /// `config` and stopped: then [`start`](Self::start) it.
    ///
    /// # Panics
    ///
    /// If [`Config::rx_queue_len`] isn't more than [`TX_SLOTS`]: there would be no room for a frame
    /// received while every slot holds a frame.
    #[must_use]
    #[expect(clippy::needless_pass_by_value, reason = "taken, so that nothing else can have them")]
    pub fn new(tx: impl OutputPin + 'static, rx: impl InputPin + 'static, config: Config) -> Self {
        assert!(config.rx_queue_len > TX_SLOTS, "a receive queue of more than {TX_SLOTS}, not {}", config.rx_queue_len);
        let (tx_gpio, rx_gpio) = (i32::from(tx.pin()), i32::from(rx.pin()));
        let shared = Internal::new(Shared {
            rx: Queue::new(config.rx_queue_len),
            room: AtomicUsize::new(config.rx_queue_len),
            rx_frames: AtomicU32::new(0),
            tx_frames: AtomicU32::new(0),
            tx_sent: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
            dropped_total: AtomicU32::new(0),
            tx_failed: AtomicU32::new(0),
            slots: AtomicUsize::new(0),
            slot_busy: Default::default(),
            slot_failed: Default::default(),
            slot_owed: Default::default(),
            handed: Default::default(),
            handed_count: AtomicU32::new(0),
            arb_lost: AtomicU32::new(0),
            bit_err: AtomicU32::new(0),
            form_err: AtomicU32::new(0),
            stuff_err: AtomicU32::new(0),
            ack_err: AtomicU32::new(0),
            other_err: AtomicU32::new(0),
            report_bus_errors: AtomicBool::new(config.bus_errors),
            auto_recover: AtomicBool::new(config.auto_recover),
            overruns: AtomicU32::new(0),
            fifo_depths: Default::default(),
            state: AtomicU32::new(twai_error_state_t_TWAI_ERROR_ACTIVE),
            state_changed: AtomicBool::new(false),
            woken: AtomicBool::new(false),
            recovering: AtomicBool::new(false),
        });
        let tx = Internal::new(core::array::from_fn(|_| TxSlot {
            // SAFETY: a plain C struct for which all-zero is valid.
            frame: unsafe { core::mem::zeroed() },
            data: [0; MAX_DATA_LEN],
        }));
        shared.slots.store(tx.as_ptr() as usize, Ordering::Relaxed);
        Self {
            tx_gpio,
            rx_gpio,
            shared,
            node: Mutex::new(Node { handle: None, config, ran: None, tx }),
        }
    }

    /// Starts the controller with its configuration, if it is stopped. Its interrupt goes to the
    /// calling thread's core, so call this from the thread that sees to the bus. If it can't start
    /// as configured and has run before, it goes back to the configuration it last ran with and
    /// starts with that; the error is returned either way, and [`Status::running`] says which
    /// became of it.
    ///
    /// # Errors
    ///
    /// The driver's, as it can't start the node as configured: a bitrate it can't make, say.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    pub fn start(&self) -> Result<(), EspError> {
        let mut node = self.node.lock().unwrap();
        if node.handle.is_some() {
            return Ok(());
        }
        let config = node.config;
        let error = match self.start_with(&mut node, config) {
            Ok(()) => return Ok(()),
            Err(e) => e,
        };
        if let Some(ran) = node.ran
            && self.start_with(&mut node, ran).is_ok()
        {
            node.config = ran;
        }
        Err(error)
    }

    /// Starts a stopped node with `config`.
    fn start_with(&self, node: &mut Node, config: Config) -> Result<(), EspError> {
        #[cfg(esp_idf_soc_twai_fd_supported)]
        let first = node.ran.is_none();
        self.shared.report_bus_errors.store(config.bus_errors, Ordering::Relaxed);
        self.shared.auto_recover.store(config.auto_recover, Ordering::Relaxed);
        let handle = start_node(self.tx_gpio, self.rx_gpio, &config, &self.shared)?;
        (node.handle, node.ran) = (Some(handle), Some(config));
        self.shared.state.store(twai_error_state_t_TWAI_ERROR_ACTIVE, Ordering::Relaxed);
        // So that a reader of the state, the confirmed channel's, sees the reset.
        self.shared.state_changed.store(true, Ordering::Relaxed);
        self.shared.recovering.store(false, Ordering::Relaxed);
        #[cfg(esp_idf_soc_twai_fd_supported)]
        if first {
            chip::log_hardware();
        }
        Ok(())
    }

    /// Sets the acceptance filters, as [`Config::with_filters`], for the next
    /// [`start`](Self::start): the TWAI takes filters only while stopped, so a running controller
    /// keeps its filters until then. A [`reconfigure`](Self::reconfigure) replaces them with its
    /// configuration's.
    ///
    /// # Errors
    ///
    /// [`TooManyFilters`] if there are more than [`FILTERS`]; the filters are unchanged.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    pub fn set_filters(&self, filters: &[Filter]) -> Result<(), TooManyFilters> {
        let set = filter_set(filters)?;
        self.node.lock().unwrap().config.filters = set;
        Ok(())
    }

    /// Stops the controller, if it is started, leaving the bus: [`start`](Self::start) rejoins
    /// it. Frames already received stay queued; any frame in a transmit slot is abandoned, and
    /// told of as [`Received::Abandoned`] after them, and every slot is free again.
    ///
    /// # Errors
    ///
    /// None yet: ESP-IDF's disable and delete of a node say nothing that would be one. It returns
    /// a `Result` as the other drivers' `stop` does.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    pub fn stop(&self) -> Result<(), EspError> {
        let mut node = self.node.lock().unwrap();
        if let Some(handle) = node.handle.take() {
            // Disabling aborts any transmission, so the slots are free again. The driver says
            // nothing of the frames it had: word of them is given here, in the room kept for it,
            // oldest first, as they were handed over.
            stop_node(handle);
            let mut slots: [usize; TX_SLOTS] = core::array::from_fn(|slot| slot);
            slots.sort_unstable_by_key(|slot| core::cmp::Reverse(self.shared.age(*slot)));
            for slot in slots {
                if self.shared.slot_owed[slot].swap(false, Ordering::Relaxed) {
                    let _ = self.shared.rx.send_back(RxFrame::tx_done(0, TX_ABANDONED, slot), 0);
                }
            }
        }
        self.free_slots();
        Ok(())
    }

    /// Whether the controller is started.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    #[must_use]
    pub fn is_running(&self) -> bool {
        self.node.lock().unwrap().handle.is_some()
    }

    /// Whether the controller is started, at `bitrate` in `mode`.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    #[must_use]
    pub fn is_running_as(&self, bitrate: u32, mode: Mode) -> bool {
        let node = self.node.lock().unwrap();
        node.handle.is_some() && node.ran.is_some_and(|ran| (ran.bitrate, ran.mode) == (bitrate, mode))
    }

    /// Stops the controller if it is started (see [`stop`](Self::stop)) and sets it up afresh with
    /// `config`, leaving it stopped: then [`start`](Self::start) it. The receive queue keeps the
    /// length [`new`](Self::new) gave it. A thread with frames on the way out waits for their
    /// reports first, as a stop abandons any the controller still has.
    ///
    /// Each start makes a new node, its error counters at 0, so there is no `reinitialize` beside
    /// this, as the ST and Microchip drivers have.
    ///
    /// # Errors
    ///
    /// As for [`stop`](Self::stop).
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    pub fn reconfigure(&self, config: Config) -> Result<(), EspError> {
        self.stop()?;
        self.node.lock().unwrap().config = config;
        Ok(())
    }

    /// Waits up to `timeout` for a received frame, or word that a transmission finished. `None`
    /// on timeout, when woken by [`wake`](Self::wake) (which it takes), or when the error state
    /// changed ([`state_change`](Self::state_change) says to what).
    #[must_use]
    pub fn recv(&self, timeout: Duration) -> Option<Received> {
        match self.take_within(TickType::from(timeout).ticks())? {
            Taken::Look => {
                let _ = self.take_wake();
                None
            }
            Taken::Received(received) => Some(received),
        }
    }

    /// What is next, without waiting, telling a marker from an empty queue, which
    /// [`recv`](Self::recv) can't: `None` if there is nothing.
    pub(crate) fn take(&self) -> Option<Taken> {
        self.take_within(0)
    }

    /// Whether another thread has [woken](Self::wake) the reader since it last asked, which it
    /// takes: so a wake is kept until a wait that ends on one asks, however many markers were
    /// taken meanwhile.
    pub(crate) fn take_wake(&self) -> bool {
        self.shared.woken.swap(false, Ordering::Acquire)
    }

    /// What is next, waiting up to `ticks`; its place in the queue is free again.
    fn take_within(&self, ticks: u32) -> Option<Taken> {
        let (rx, _) = self.shared.rx.recv_front(ticks)?;
        self.shared.give_room();
        Some(match rx.id {
            WAKE_ID => Taken::Look,
            BUS_ERROR_ID => Taken::Received(Received::BusError(match rx.dlc {
                BUS_ERROR_BIT => BusErrorKind::Bit,
                BUS_ERROR_FORM => BusErrorKind::Form,
                BUS_ERROR_STUFF => BusErrorKind::Stuff,
                BUS_ERROR_ACK => BusErrorKind::Acknowledgement,
                _ => BusErrorKind::Other,
            })),
            TX_DONE_ID => {
                let slot = rx.data[0].into();
                Taken::Received(match rx.dlc {
                    TX_ABANDONED => Received::Abandoned { slot },
                    TX_CANCELLED => Received::Cancelled { slot },
                    how => Received::TxDone { at_us: rx.ts, ok: how == TX_SENT, slot },
                })
            }
            // Not a frame this crate can hold: nothing to say of it, but the reader looks round.
            _ => match rx.to_frame() {
                Some(frame) => Taken::Received(Received::Frame { frame, at_us: rx.ts }),
                None => Taken::Look,
            },
        })
    }

    /// Waits up to `timeout` for something for [`recv`](Self::recv) to return, or a
    /// [`wake`](Self::wake), and leaves it there; returns whether there is. For an executor to sleep
    /// on, its task reading the queue itself.
    #[must_use]
    pub fn wait(&self, timeout: Duration) -> bool {
        self.shared.rx.peek_front(TickType::from(timeout).ticks()).is_some()
    }

    /// Ends the reader's wait in [`recv`](Self::recv), or the confirmed channel's
    /// [`receive_event_timeout`](can_hal::ReceiveEvents::receive_event_timeout), early, with
    /// nothing: another thread has something for it to do. A reader not waiting keeps the wake
    /// for its next such wait.
    pub fn wake(&self) {
        // The flag first, so that a reader the marker rouses sees it.
        self.shared.woken.store(true, Ordering::Release);
        // No room: the reader has frames to wake it anyway, as no more than TX_SLOTS places are
        // kept.
        if self.shared.take_room() && self.shared.rx.send_back(RxFrame::wake(), 0).is_err() {
            self.shared.give_room();
        }
    }

    /// Sends the frame in `slot` again if the driver finished it without success (it does, now and
    /// then, under load, though the controller should retry by itself): called when the reader
    /// hears of the failure.
    ///
    /// # Errors
    ///
    /// `ESP_ERR_INVALID_STATE` if the controller is stopped, or the slot holds no frame that
    /// failed (a stop freed it); `ESP_ERR_TIMEOUT` if there is no room for word of it; else the
    /// driver's, as it can't take the frame. The slot is left as it was.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    pub fn retry(&self, slot: usize) -> Result<(), EspError> {
        let node = self.node.lock().unwrap();
        let Some(handle) = node.handle else {
            return Err(EspError::from_infallible::<ESP_ERR_INVALID_STATE>());
        };
        let (Some(failed), Some(owed)) = (self.shared.slot_failed.get(slot), self.shared.slot_owed.get(slot)) else {
            return Err(EspError::from_infallible::<ESP_ERR_INVALID_STATE>());
        };
        if !failed.load(Ordering::Relaxed) {
            return Err(EspError::from_infallible::<ESP_ERR_INVALID_STATE>());
        }
        if !self.shared.take_room() {
            return Err(EspError::from_infallible::<ESP_ERR_TIMEOUT>());
        }
        // Handed over, owed and no longer failed before the driver has it: the interrupt may come
        // at once.
        self.shared.hand_over(slot);
        owed.store(true, Ordering::Release);
        failed.store(false, Ordering::Relaxed);
        if let Err(e) = esp!(unsafe { twai_node_transmit(handle, &raw const node.tx[slot].frame, 0) }) {
            owed.store(false, Ordering::Relaxed);
            failed.store(true, Ordering::Relaxed);
            self.shared.give_room();
            return Err(e);
        }
        Ok(())
    }

    /// Asks the controller to abort the frame in its buffer, unless it has started. The controller
    /// says it finished through [`recv`](Self::recv), as for any frame: **with success**, sent or
    /// not, on an ESP32-S3 (seen on the bus: it marks the transmission complete on an abort, and
    /// counts it in [`Status::tx_sent`]); without, if it didn't go, on an ESP32-S31 (by its
    /// driver's source, and counted in [`Status::tx_failed`]). [`release`](Self::release) frees
    /// the slot, if a failure left it held. Frames in the driver's queue go on to the buffer as
    /// ever: the driver has no way to take those back, and on an ESP32-S31 only its first buffer is
    /// aborted, so give frames one at a time to use this.
    ///
    /// Returns whether the controller is sure it withdrew the frame before it started, which only
    /// an ESP32-S3 says, from its status just before and after: then its word of success means
    /// only that the abort took. Otherwise the frame may yet go: an ESP32-S31 says whether it did
    /// when it finishes, an ESP32-S3 doesn't.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    pub fn abort(&self) -> bool {
        let node = self.node.lock().unwrap();
        node.handle.is_some() && chip::abort()
    }

    /// Frees `slot`, whose frame the controller finished with and whose sender doesn't want it sent
    /// again: called when the reader hears of it.
    pub fn release(&self, slot: usize) {
        if let (Some(busy), Some(failed)) = (self.shared.slot_busy.get(slot), self.shared.slot_failed.get(slot)) {
            busy.store(false, Ordering::Relaxed);
            failed.store(false, Ordering::Relaxed);
        }
    }

    fn free_slots(&self) {
        for (busy, failed) in self.shared.slot_busy.iter().zip(&self.shared.slot_failed) {
            busy.store(false, Ordering::Relaxed);
            failed.store(false, Ordering::Relaxed);
        }
    }

    /// Hands `frame` to the controller in slot `index`, which the caller knows to be free: it has
    /// heard, through [`recv`](Self::recv), that the controller finished with the frame last put
    /// there (the interrupt frees the slot before the reader reads its marker, so the reader, not
    /// the slot, says when it may be reused). Returns once the frame is queued, not when it is
    /// sent.
    ///
    /// # Errors
    ///
    /// `ESP_ERR_TIMEOUT` if the controller hasn't finished with the slot, or the receive queue has
    /// no room kept for word of the frame (frames waiting for the reader fill it); `ESP_ERR_INVALID_STATE`
    /// if it is stopped; else the driver's, as it can't take the frame (bus-off, say).
    ///
    /// # Panics
    ///
    /// If `index` isn't under [`TX_SLOTS`], or another thread panicked holding the controller.
    pub fn send(&self, frame: &Frame, index: usize) -> Result<(), EspError> {
        let mut node = self.node.lock().unwrap();
        let Some(handle) = node.handle else {
            return Err(EspError::from_infallible::<ESP_ERR_INVALID_STATE>());
        };
        if self.shared.slot_busy[index].load(Ordering::Relaxed) || !self.shared.take_room() {
            return Err(EspError::from_infallible::<ESP_ERR_TIMEOUT>());
        }
        let slot = &mut node.tx[index];
        slot.data[..frame.data().len()].copy_from_slice(frame.data());
        let header = &mut slot.frame.header;
        header.id = frame.id();
        header.dlc = frame.dlc().into();
        let flags = &mut header.__bindgen_anon_1;
        flags.set_ide(frame.is_extended().into());
        flags.set_rtr((frame.kind() == Kind::Remote).into());
        flags.set_fdf((frame.kind() == Kind::Fd).into());
        flags.set_brs((frame.fd_flags() & FD_BRS != 0).into());
        flags.set_esi(0);
        slot.frame.buffer = slot.data.as_mut_ptr();
        // The driver refuses a DLC other than its buffer's length's, so a classic DLC of 9 to 15
        // (8 bytes) goes with none: the driver then takes the DLC alone, and its HAL sends the DLC's
        // bytes from the buffer, 8 at most for a classic frame (ESP-IDF 6.1: `_node_queue_tx`,
        // `twai_hal_format_frame`).
        slot.frame.buffer_len = if frame.kind() == Kind::Data && frame.dlc() > 8 { 0 } else { frame.data().len() };
        // Handed over, busy and owed before the driver has it: the interrupt may free it at once.
        self.shared.hand_over(index);
        self.shared.slot_busy[index].store(true, Ordering::Relaxed);
        self.shared.slot_owed[index].store(true, Ordering::Release);
        if let Err(e) = esp!(unsafe { twai_node_transmit(handle, &raw const slot.frame, 0) }) {
            self.shared.slot_busy[index].store(false, Ordering::Relaxed);
            self.shared.slot_owed[index].store(false, Ordering::Relaxed);
            self.shared.give_room();
            return Err(e);
        }
        self.shared.tx_frames.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    /// The controller's configuration, state and counts.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    #[must_use]
    pub fn status(&self) -> Status {
        let node = self.node.lock().unwrap();
        // SAFETY: plain C structs for which all-zero is valid.
        let mut status: twai_node_status_t = unsafe { core::mem::zeroed() };
        let mut record: twai_node_record_t = unsafe { core::mem::zeroed() };
        let ok = node.handle.is_some_and(|handle| unsafe { twai_node_get_info(handle, &raw mut status, &raw mut record) } == ESP_OK);
        let shared = &self.shared;
        Status {
            running: node.handle.is_some(),
            bitrate: node.ran.map_or(0, |ran| ran.bitrate),
            mode: node.ran.map_or(Mode::Normal, |ran| ran.mode),
            state: ok.then(|| State::from(status.state)),
            error_counters: ok.then_some((status.tx_error_count.into(), status.rx_error_count.into())),
            rx_frames: count(&shared.rx_frames),
            tx_frames: count(&shared.tx_frames),
            tx_sent: count(&shared.tx_sent),
            dropped: count(&shared.dropped_total),
            tx_failed: count(&shared.tx_failed),
            bus_errors: ok.then(|| record.bus_err_num.into()),
            arbitration_lost: count(&shared.arb_lost),
            bit: count(&shared.bit_err),
            form: count(&shared.form_err),
            stuff: count(&shared.stuff_err),
            ack: count(&shared.ack_err),
            other: count(&shared.other_err),
            overruns: count(&shared.overruns),
            fifo_depths: shared.fifo_depths.each_ref().map(count),
        }
    }

    /// Frames dropped since the last call because the receive queue was full or the controller's
    /// FIFO overran.
    #[must_use]
    pub fn take_dropped(&self) -> u32 {
        self.shared.dropped.swap(0, Ordering::Relaxed)
    }

    /// The error state, if it changed since the last call.
    #[must_use]
    ///
    /// With [`Config::auto_recover`], a change to bus-off starts the recovery here. An error
    /// starting it isn't returned: [`recover`](Self::recover) can try again.
    pub fn state_change(&self) -> Option<State> {
        let state = self.shared.state_changed.swap(false, Ordering::Relaxed).then(|| State::from(self.shared.state.load(Ordering::Relaxed)))?;
        if state == State::BusOff && self.shared.auto_recover.load(Ordering::Relaxed) {
            let _ = self.recover();
        }
        Some(state)
    }

    /// Starts recovery from bus-off: the controller rejoins the bus after seeing 129 × 11
    /// recessive bits. If it isn't bus-off, or its recovery has started, this does nothing: on
    /// the FD controller, asking again could restart the recovery.
    ///
    /// # Errors
    ///
    /// `ESP_ERR_INVALID_STATE` if it is stopped; else the driver's.
    ///
    /// # Panics
    ///
    /// If another thread panicked holding the controller.
    pub fn recover(&self) -> Result<(), EspError> {
        let node = self.node.lock().unwrap();
        let Some(handle) = node.handle else {
            return Err(EspError::from_infallible::<ESP_ERR_INVALID_STATE>());
        };
        if self.shared.state.load(Ordering::Relaxed) != twai_error_state_t_TWAI_ERROR_BUS_OFF || self.shared.recovering.load(Ordering::Relaxed) {
            return Ok(());
        }
        match esp!(unsafe { twai_node_recover(handle) }) {
            Ok(()) => {
                self.shared.recovering.store(true, Ordering::Relaxed);
                Ok(())
            }
            // The driver's own state says it isn't bus-off: it changed meanwhile.
            Err(e) if e.code() == ESP_ERR_INVALID_STATE => Ok(()),
            Err(e) => Err(e),
        }
    }
}

impl Shared {
    /// Takes a place in the receive queue, if one is free besides those kept: for anything put in
    /// it, or kept for word of a frame handed over. Inlined, and only atomics: the interrupt
    /// handlers use it, and must not call into flash.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[inline(always)]
    fn take_room(&self) -> bool {
        let mut room = self.room.load(Ordering::Relaxed);
        while room > 0 {
            match self.room.compare_exchange_weak(room, room - 1, Ordering::Relaxed, Ordering::Relaxed) {
                Ok(_) => return true,
                Err(now) => room = now,
            }
        }
        false
    }

    /// Takes a place in the receive queue as [`take_room`](Self::take_room) does, but only while
    /// more than [`BUS_ERROR_MARGIN`] are free: for a bus error, which frames come before.
    /// Inlined, as `take_room` is.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[inline(always)]
    fn take_spare_room(&self) -> bool {
        let mut room = self.room.load(Ordering::Relaxed);
        while room > BUS_ERROR_MARGIN {
            match self.room.compare_exchange_weak(room, room - 1, Ordering::Relaxed, Ordering::Relaxed) {
                Ok(_) => return true,
                Err(now) => room = now,
            }
        }
        false
    }

    /// Gives back a place taken: something was taken out of the queue, or never went in.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[inline(always)]
    fn give_room(&self) {
        self.room.fetch_add(1, Ordering::Relaxed);
    }

    /// Notes that the frame in `slot` is handed over now: before it is owed, so that a slot being
    /// handed over is never taken for an older one. With the controller held.
    fn hand_over(&self, slot: usize) {
        let count = self.handed_count.load(Ordering::Relaxed);
        self.handed[slot].store(count, Ordering::Relaxed);
        self.handed_count.store(count.wrapping_add(1), Ordering::Release);
    }

    /// How many frames have been handed over since the frame in `slot` was: the oldest has the
    /// most. Inlined, as [`take_room`](Self::take_room) is.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[inline(always)]
    fn age(&self, slot: usize) -> u32 {
        self.handed_count.load(Ordering::Acquire).wrapping_sub(self.handed[slot].load(Ordering::Relaxed))
    }
}

fn count(counter: &AtomicU32) -> u64 {
    counter.load(Ordering::Relaxed).into()
}

impl Drop for Twai {
    fn drop(&mut self) {
        if let Ok(node) = self.node.get_mut()
            && let Some(handle) = node.handle
        {
            stop_node(handle);
        }
    }
}

/// Creates, hooks up and enables a node.
fn start_node(tx_gpio: i32, rx_gpio: i32, node_config: &Config, shared: &Shared) -> Result<twai_node_handle_t, EspError> {
    let (bitrate, mode, filters) = (node_config.bitrate, node_config.mode, &node_config.filters);
    // SAFETY: a plain C struct for which all-zero is a valid default.
    let mut config: twai_onchip_node_config_t = unsafe { core::mem::zeroed() };
    config.io_cfg.tx = tx_gpio;
    config.io_cfg.rx = rx_gpio;
    config.io_cfg.quanta_clk_out = -1;
    config.io_cfg.bus_off_indicator = -1;
    config.bit_timing.bitrate = bitrate;
    config.fail_retry_cnt = TX_RETRIES;
    config.tx_queue_depth = u32::try_from(TX_SLOTS).unwrap_or(u32::MAX);
    #[cfg(esp_idf_soc_twai_fd_supported)]
    {
        config.timestamp_resolution_hz = chip::STAMPS_HZ;
    }
    match mode {
        Mode::Normal => {}
        Mode::ListenOnly => config.flags.set_enable_listen_only(1),
        Mode::Loopback => {
            config.flags.set_enable_self_test(1);
            config.flags.set_enable_loopback(1);
        }
    }

    let mut handle = ptr::null_mut();
    esp!(unsafe { twai_new_node_onchip(&raw const config, &raw mut handle) })?;
    let callbacks = twai_event_callbacks_t {
        on_tx_done: Some(on_tx_done),
        on_rx_done: Some(on_rx_done),
        on_state_change: Some(on_state_change),
        on_error: Some(on_error),
    };
    let started = set_node_timing(handle, bitrate)
        .and_then(|()| set_node_filters(handle, filters))
        .and_then(|()| esp!(unsafe { twai_node_register_event_callbacks(handle, &raw const callbacks, ptr::from_ref::<Shared>(shared) as *mut c_void) }))
        .and_then(|()| esp!(unsafe { twai_node_enable(handle) }));
    match started {
        Ok(()) => Ok(handle),
        Err(e) => {
            unsafe { twai_node_delete(handle) };
            Err(e)
        }
    }
}

/// Sets a node not yet enabled to this crate's timing for `bitrate` ([`timing`]): can-common's
/// solver's, at ESP-IDF's sample points. A bitrate the controller can't run exactly keeps ESP-IDF's.
fn set_node_timing(handle: twai_node_handle_t, bitrate: u32) -> Result<(), EspError> {
    let Some(timing) = timing::for_bitrate(bitrate, &chip::TIMING) else { return Ok(()) };
    // SAFETY: a node just made and not enabled, as the driver wants for a change of timing.
    esp!(unsafe { twai_node_reconfig_timing(handle, &raw const timing, ptr::null()) })
}

/// Writes `filters` into a node not yet enabled: each in a mask filter, the rest closed (an
/// identifier and mask of all ones, ESP-IDF's "full close"). With no filters the node keeps
/// ESP-IDF's default, accepting everything.
fn set_node_filters(handle: twai_node_handle_t, filters: &Filters) -> Result<(), EspError> {
    if filters.iter().all(Option::is_none) {
        return Ok(());
    }
    for (index, filter) in filters.iter().enumerate() {
        // SAFETY: a plain C struct for which all-zero is a valid default.
        let mut config: twai_mask_filter_config_t = unsafe { core::mem::zeroed() };
        match filter {
            Some((CanId::Standard(id), mask)) => {
                config.__bindgen_anon_1.id = u32::from(*id) & 0x7FF;
                config.mask = mask & 0x7FF;
            }
            Some((CanId::Extended(id), mask)) => {
                config.__bindgen_anon_1.id = id & 0x1FFF_FFFF;
                config.mask = mask & 0x1FFF_FFFF;
                config.__bindgen_anon_2.set_is_ext(1);
            }
            None => {
                config.__bindgen_anon_1.id = u32::MAX;
                config.mask = u32::MAX;
            }
        }
        #[expect(clippy::cast_possible_truncation, reason = "a handful")]
        let index = index as u8;
        esp!(unsafe { twai_node_config_mask_filter(handle, index, &raw const config) })?;
    }
    Ok(())
}

fn stop_node(handle: twai_node_handle_t) {
    unsafe { twai_node_disable(handle) };
    unsafe { twai_node_delete(handle) };
}

impl RxFrame {
    /// The marker that wakes the reader with nothing to read. Inlined: the interrupt handlers use
    /// it, and must not call into flash.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[inline(always)]
    fn wake() -> Self {
        RxFrame {
            id: WAKE_ID,
            dlc: 0,
            ext: false,
            rtr: false,
            fd: false,
            fd_flags: 0,
            ts: 0,
            data: [0; MAX_DATA_LEN],
        }
    }

    /// The marker that tells the reader the transmission from `slot` ended at `ts`, `how`
    /// ([`TX_SENT`], [`TX_FAILED`] or [`TX_ABANDONED`]). Inlined, as [`wake`](Self::wake) is.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[expect(clippy::cast_possible_truncation, reason = "a transmit slot's index, under TX_SLOTS")]
    #[inline(always)]
    fn tx_done(ts: u64, how: u8, slot: usize) -> Self {
        let mut marker = RxFrame { id: TX_DONE_ID, dlc: how, ts, ..Self::wake() };
        marker.data[0] = slot as u8;
        marker
    }

    /// The marker that tells the reader of a bus error of `kind` ([`BUS_ERROR_BIT`] and the
    /// others). Inlined, as [`wake`](Self::wake) is.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[inline(always)]
    fn bus_error(kind: u8) -> Self {
        RxFrame { id: BUS_ERROR_ID, dlc: kind, ..Self::wake() }
    }

    fn to_frame(self) -> Option<Frame> {
        if self.fd {
            Frame::new_fd(self.id, self.ext, self.fd_flags, &self.data[..fd_dlc_to_len(self.dlc)])
        } else if self.rtr {
            Frame::new_remote(self.id, self.ext, self.dlc)
        } else {
            // A DLC of 9 to 15 is 8 bytes, and kept.
            Frame::new_with_dlc(self.id, self.ext, &self.data[..usize::from(self.dlc.min(8))], self.dlc)
        }
    }
}

/// Runs in the interrupt handler: copies the frame into the queue.
///
/// The handlers live in IRAM, and run even while the flash cache is off (with
/// `CONFIG_TWAI_ISR_CACHE_SAFE`): otherwise a flash write holds them off for milliseconds, and the
/// controller's receive FIFO overruns (at 4 frames on an ESP32-S3). They must touch only IRAM, ROM
/// and internal RAM.
#[unsafe(link_section = ".iram1.esp_twai_on_rx_done")]
unsafe extern "C" fn on_rx_done(handle: twai_node_handle_t, _event: *const twai_rx_done_event_data_t, ctx: *mut c_void) -> bool {
    // SAFETY: `ctx` is the `Shared` registered with the callbacks, which outlives the node.
    let shared = unsafe { &*(ctx as *const Shared) };
    let mut rx = RxFrame { id: 0, ..RxFrame::wake() };
    // SAFETY: a plain C struct for which all-zero is valid.
    let mut frame: twai_frame_t = unsafe { core::mem::zeroed() };
    frame.buffer = rx.data.as_mut_ptr();
    frame.buffer_len = rx.data.len();
    if unsafe { twai_node_receive_from_isr(handle, &raw mut frame) } != ESP_OK {
        return false;
    }
    #[expect(clippy::cast_sign_loss, reason = "time since boot, never negative; no calls in the handler")]
    {
        rx.ts = unsafe { esp_timer_get_time() } as u64;
    }
    // The driver has released this frame from the FIFO. What it found waiting, and whether the
    // next is one the FIFO had no room for: the driver releases those without a word.
    let (overran, waiting) = chip::after_read();
    let depth = waiting + 1;
    shared.fifo_depths[depth.min(5) - 1].fetch_add(1, Ordering::Relaxed);
    if overran {
        shared.overruns.fetch_add(1, Ordering::Relaxed);
        shared.dropped.fetch_add(1, Ordering::Relaxed);
        shared.dropped_total.fetch_add(1, Ordering::Relaxed);
    }
    let header = &frame.header;
    let flags = &header.__bindgen_anon_1;
    rx.id = header.id;
    #[expect(clippy::cast_possible_truncation, reason = "a DLC is four bits; no calls in the handler")]
    {
        rx.dlc = header.dlc as u8;
    }
    #[cfg(esp_idf_soc_twai_fd_supported)]
    {
        // SAFETY: of a received frame's header, this is the field of the union the driver writes.
        rx.ts = unsafe { header.__bindgen_anon_2.timestamp };
    }
    rx.ext = flags.ide() != 0;
    rx.rtr = flags.rtr() != 0;
    rx.fd = flags.fdf() != 0;
    if flags.brs() != 0 {
        rx.fd_flags |= FD_BRS;
    }
    if flags.esi() != 0 {
        rx.fd_flags |= FD_ESI;
    }
    shared.rx_frames.fetch_add(1, Ordering::Relaxed);
    // Only into a place nobody has taken: the rest are kept for word of the frames handed over.
    if shared.take_room()
        && let Some(woken) = queue_from_isr(shared, &rx)
    {
        woken
    } else {
        shared.dropped.fetch_add(1, Ordering::Relaxed);
        shared.dropped_total.fetch_add(1, Ordering::Relaxed);
        false
    }
}

/// Queues `frame` from an interrupt handler, into a place taken for it, returning whether that
/// woke a higher-priority task, or `None` (and the place given back) if the queue is full, which
/// it never is with a place taken. FreeRTOS directly: it is in IRAM, where `Queue`'s generic
/// methods would be compiled into flash.
#[inline(always)]
fn queue_from_isr(shared: &Shared, frame: &RxFrame) -> Option<bool> {
    const SEND_TO_BACK: BaseType_t = 0;
    let mut woken: BaseType_t = 0;
    // SAFETY: the queue holds `RxFrame`s, copied in from `frame`.
    let sent = unsafe { xQueueGenericSendFromISR(shared.rx.as_raw(), ptr::from_ref(frame).cast(), &raw mut woken, SEND_TO_BACK) };
    if sent == 0 {
        shared.give_room();
        return None;
    }
    Some(woken != 0)
}

/// Called from the driver's interrupt when a transmission finishes: its slot is freed, or if it
/// failed, counted and marked to be sent again. Either way the reader is told, with the time: the
/// frame was on the bus then, and the slot is free for the next. The place for it was kept when
/// the frame was handed over.
#[unsafe(link_section = ".iram1.esp_twai_on_tx_done")]
unsafe extern "C" fn on_tx_done(_handle: twai_node_handle_t, event: *const twai_tx_done_event_data_t, ctx: *mut c_void) -> bool {
    // SAFETY: as in `on_rx_done`; `event` is valid for the call.
    let (shared, event) = unsafe { (&*(ctx as *const Shared), &*event) };
    #[expect(clippy::cast_sign_loss, reason = "time since boot, never negative; no calls in the handler")]
    let ts = unsafe { esp_timer_get_time() } as u64;
    let base = shared.slots.load(Ordering::Relaxed);
    let slot = (event.done_tx_frame as usize).wrapping_sub(base) / size_of::<TxSlot>();
    // Not a frame of ours, or word of it already given (by a stop, or going bus-off): nobody waits
    // for it, and a stale word could be taken for that of the slot's next frame, nor is the slot
    // its frame's any longer.
    if slot >= TX_SLOTS || !shared.slot_owed[slot].swap(false, Ordering::Relaxed) {
        return false;
    }
    if event.is_tx_success {
        shared.slot_busy[slot].store(false, Ordering::Relaxed);
        shared.tx_sent.fetch_add(1, Ordering::Relaxed);
    } else {
        shared.tx_failed.fetch_add(1, Ordering::Relaxed);
        shared.slot_failed[slot].store(true, Ordering::Relaxed);
    }
    let how = if event.is_tx_success { TX_SENT } else { TX_FAILED };
    queue_from_isr(shared, &RxFrame::tx_done(ts, how, slot)).unwrap_or(false)
}

/// Called from the driver's interrupt on a bus error or arbitration lost: counts each kind
/// flagged, or a bus error of another kind when none is (the driver flags at most one kind of bus
/// error, and has no flag for a CRC error), and, when bus errors are reported and there is room to
/// spare, queues the first kind of bus error flagged.
#[unsafe(link_section = ".iram1.esp_twai_on_error")]
unsafe extern "C" fn on_error(_handle: twai_node_handle_t, event: *const twai_error_event_data_t, ctx: *mut c_void) -> bool {
    // SAFETY: as in `on_rx_done`; `event` is valid for the call, and the flags are a union of the
    // bits and their word.
    let (shared, event) = unsafe { (&*(ctx as *const Shared), &*event) };
    let flags = unsafe { event.err_flags.val };
    let counters = [&shared.arb_lost, &shared.bit_err, &shared.form_err, &shared.stuff_err, &shared.ack_err];
    // A plain loop: an iterator's methods were compiled into flash.
    let mut bit = 0;
    while bit < counters.len() {
        if flags & (1 << bit) != 0 {
            counters[bit].fetch_add(1, Ordering::Relaxed);
        }
        bit += 1;
    }
    if flags & ((1 << counters.len()) - 1) == 0 {
        shared.other_err.fetch_add(1, Ordering::Relaxed);
    }
    if !shared.report_bus_errors.load(Ordering::Relaxed) {
        return false;
    }
    // The first bus error flagged (bit 0 is lost arbitration, not an error).
    let mut kind = BUS_ERROR_BIT;
    while kind <= BUS_ERROR_ACK && flags & (1 << kind) == 0 {
        kind += 1;
    }
    if kind > BUS_ERROR_ACK || !shared.take_spare_room() {
        return false;
    }
    queue_from_isr(shared, &RxFrame::bus_error(kind)).unwrap_or(false)
}

/// Called from the driver's interrupt when the error state changes: noted, and the reader woken to
/// see it, which it may otherwise not be for a long time (nothing comes once the controller is
/// bus-off). No room: the reader has frames to wake it anyway, as no more than [`TX_SLOTS`] places
/// are kept.
#[unsafe(link_section = ".iram1.esp_twai_on_state_change")]
unsafe extern "C" fn on_state_change(_handle: twai_node_handle_t, event: *const twai_state_change_event_data_t, ctx: *mut c_void) -> bool {
    // SAFETY: as in `on_rx_done`; `event` is valid for the call.
    let (shared, event) = unsafe { (&*(ctx as *const Shared), &*event) };
    shared.state.store(event.new_sta, Ordering::Relaxed);
    if event.new_sta != twai_error_state_t_TWAI_ERROR_BUS_OFF {
        shared.recovering.store(false, Ordering::Relaxed);
    }
    shared.state_changed.store(true, Ordering::Relaxed);
    // The marker first, so that the reader hears of bus-off before the frame it cancelled.
    let woken = shared.take_room() && queue_from_isr(shared, &RxFrame::wake()).unwrap_or(false);
    #[cfg(not(esp_idf_soc_twai_fd_supported))]
    if event.new_sta == twai_error_state_t_TWAI_ERROR_BUS_OFF {
        return cancel_on_bus_off(shared) || woken;
    }
    woken
}

/// On going bus-off, from the state-change interrupt, the ESP32-S3's: tells the reader the frame in
/// the controller's buffer was cancelled, and frees its slot. Returns whether that woke a
/// higher-priority task.
///
/// The controller halts its transmission on going bus-off without a transmit interrupt, so the
/// driver calls no `on_tx_done` for it; and on recovery it starts the next frame from its queue,
/// or marks itself idle, forgetting the halted one (ESP-IDF 6.1: `esp_twai_onchip.c`,
/// `_node_isr_main`). The controller has one buffer, which the driver fills from its queue in
/// order, so the frame in it is the oldest owed word; the others are in the driver's queue, and go
/// after recovery. The FD controller is set to fail every buffer on going bus-off, and the driver
/// reports each.
#[cfg(not(esp_idf_soc_twai_fd_supported))]
#[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
#[inline(always)]
fn cancel_on_bus_off(shared: &Shared) -> bool {
    // A plain loop: an iterator's methods were compiled into flash.
    let mut oldest = TX_SLOTS;
    let mut oldest_age = 0;
    let mut slot = 0;
    while slot < TX_SLOTS {
        if shared.slot_owed[slot].load(Ordering::Acquire) {
            let age = shared.age(slot);
            if oldest == TX_SLOTS || age > oldest_age {
                (oldest, oldest_age) = (slot, age);
            }
        }
        slot += 1;
    }
    // None owed, or its word given meanwhile.
    if oldest >= TX_SLOTS || !shared.slot_owed[oldest].swap(false, Ordering::Relaxed) {
        return false;
    }
    shared.tx_failed.fetch_add(1, Ordering::Relaxed);
    shared.slot_failed[oldest].store(false, Ordering::Relaxed);
    shared.slot_busy[oldest].store(false, Ordering::Relaxed);
    // Into the place kept for word of it.
    queue_from_isr(shared, &RxFrame::tx_done(0, TX_CANCELLED, oldest)).unwrap_or(false)
}
