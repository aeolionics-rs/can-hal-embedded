# can-hal-esp-idf

The ESP32's on-chip CAN controller (TWAI) for std Rust on ESP-IDF 5.5 or later, on its
`twai_node_*` API: frames in and out, each timed on the chip's monotonic clock in its interrupt
handler; the controller's error state, with recovery from bus-off; and counts of what it received,
sent, dropped and failed, the receive FIFO's overruns and depth among them.

It knows nothing of the protocols above CAN, such as J1939: those are for whoever uses it.

A classic frame keeps its DLC, 9 to 15 among them: ISO 11898-1 has those mean 8 bytes, and a
protocol above CAN may give the code a meaning of its own. ESP-IDF's driver refuses a DLC other
than its buffer's length, so such a frame is handed over with the DLC alone, and its HAL sends the
8 bytes from the buffer.

- `Twai`: the controller. Received frames and word of each transmission finished come through one
  queue, filled by interrupt handlers in IRAM, so one thread receives and sends; frames go into
  four transmit slots, and a frame that fails is sent again. The queue keeps room for word of
  every frame handed over: a frame received is dropped and counted rather than take it, and a
  frame is refused rather than handed over without it. A stop tells of the frames it abandons.
  Its life cycle is the ST and Microchip drivers': `new` with a `Config` (bitrate, mode, filters,
  queue length) leaves it stopped, `start` and `stop` it, and `reconfigure` with another `Config`,
  which leaves it stopped. `wait` blocks until there is something to receive and leaves it there,
  for an executor to sleep on. Its bit timing is can-common's solver's, at ESP-IDF's sample points: the most quanta that
  reach the sample point, and a sync jump width as wide as phase segment 2 rather than ESP-IDF's
  half of it. On the S3 at 250 kbit/s, ESP-IDF's one quantum (200 ns) left the controller flagging
  about one frame in 300 that the rest of a bus had taken.
- `ConfirmedChannel`: the controller as a confirmed channel of can-hal's frames (`ConfirmedTransmit`
  and `ReceiveEvents`): each frame handed over only when there is room, reported once its
  transmission ends, in the order handed over, among the frames received and the changes of error
  state. Classic `CanFrame`s (`new`), or classic and FD `can_hal::Frame`s on a controller with CAN FD
  (`new_fd`). The driver can't be asked to take back its queue, so a sender that may need to gives it
  one frame at a time (a capacity of 1), and the one in the controller is aborted unless it has
  started. A sender that keeps frames waiting, each with a tag of its own, and takes back those it may
  no longer send, keeps them in a queue of its own over it. `AsyncReceiveEvents` waits for an event
  under this crate's `executor` only, which sleeps on the controller's queue (the `wait` example).
- Acceptance filters: the chip's mask filters (`FILTERS`: one on the S3, three on the S31's
  TWAI-FD), each a can-hal `Filter`, exactly or refused with `TooManyFilters`. The controller takes
  them only while stopped, so they are set in the `Config` (`with_filters`) or with
  `Twai::set_filters` for the next start or reconfiguration; can-hal's `Filterable` is for filters
  changed live, and isn't implemented. With none, every frame is received.
- `Frame`: classic or FD, standard or extended, data or remote, sized for FD's 64 bytes.
- `executor`: runs a task on its thread, asleep on the controller's queue, so the interrupt wakes
  the thread directly. Not tokio: its sleep needs an `eventfd`, which isn't in IRAM, while the interrupt
  runs with the flash cache off. Start the controller from the same core as the thread, as its
  interrupt goes to the core that starts it.

A firmware using it should set `CONFIG_TWAI_ISR_CACHE_SAFE=y`, so the driver's interrupt runs while
flash is written: held off, the controller's 4-frame receive FIFO overruns.

## Building

For the ESP32-S3, with the `esp` toolchain (`espup install`), `cargo build --release --example loopback` builds the
example, which sends frames to itself in self-test loopback and logs what comes back; `cargo run
--release --example loopback` flashes and runs it (CAN TX and RX on GPIO 5 and 6, or
`ESP_TWAI_TX`/`ESP_TWAI_RX` at build time). The `abort` example checks on a real bus, with another
device keeping it busy, that a frame the controller is waiting to send can be taken back. `frames`
checks classic DLCs: the frame type's rules, can-hal's frames to and from, and every data and remote
DLC sent and heard back in self-test loopback (standard id 0x7A0, on the wire too if it's on a bus).
`confirmed` checks the confirmed channel of classic frames on a bus; `confirmed_fd` the channel of
can-hal's `Frame`s, classic or FD (`ConfirmedChannel::new_fd`, for the S31), with classic frames
only, as FD frames upset a bus of classic controllers. FD frames go at the nominal bitrate: the
controller is started without a data-phase timing, so one with the bit rate switch is refused. `filters` checks the acceptance filters in self-test
loopback: from the configuration, set for a restart, as many as the chip holds, one too many, and
none. `events` checks the error warning, bus errors and why a frame was given up, with no bus (GPIO 7
and 8, free on an AtomS3 Lite). `wait` checks the async wait on the crate's executor in self-test
loopback (build with `ESP_TWAI_TX` and `ESP_TWAI_RX` both 7 to keep off the bus): a wait that loses a
race with a timer loses nothing, and one after a frame ends with the events left to take.

For the ESP32-S31 function coreboard, with the same toolchain, `cargo build-s31-coreboard --example loopback`
and `cargo run-s31-coreboard --example loopback`: see `boards/s31-coreboard/`. CAN TX and RX are on GPIO 48 and 47. With
no transceiver, `ESP_TWAI_TX=47` puts both on one pin, so the controller hears itself. Loopback still
drives a bus it is wired to; on a live bus use `onbus`, which listens first and sends only
proprietary frames. `pins` only reads the two pins, with a pull-up, and says which carries the bus's
traffic. `idle` holds TX high and does nothing else, so a reset doesn't run a test on the bus. `rate` measures
the back-to-back rate; `restart` and `stop` stop the controller under traffic and just after a frame
finished, the second to check on espressif/esp-idf#18803, which ESP-IDF fixed in v6.1.1. `configure` starts and restarts it (`Twai::reconfigure`, then `start`), with a bitrate it can't
run, frames seen home through the confirmed channel first, and one left in it, which the channel gives up
on. A
firmware using this crate has one `Twai` on this chip, as the crate's register reads are
the first controller's and the driver doesn't say which a node got. What differs goes by the controller
as ESP-IDF names it, `twai` or `twaifd` (`esp_idf_soc_twai_fd_supported`), not the chip: the C5 has the
same FD controller, but only the S31's has been run fully (the C5's has run `events`). `TX_BUFFERS` says how many frames it can hold to send. Received frames are timed by the
controller there, at the frame's end, rather than in the interrupt handler.

Cargo.lock is resolved for whichever chip built last. Cargo warns of the S31's patches "not used"
once they are in it; they are (`cargo tree --config boards/s31-coreboard/config.toml --target
riscv32imafc-esp-espidf -i esp-idf-sys`).
