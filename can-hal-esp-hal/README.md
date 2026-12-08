can-hal-esp-hal
===============

`no_std` [can-hal](https://github.com/aeolionics-rs/can-hal-rs) backends for
the ESP32's CAN controllers, over esp-hal's own drivers rather than registers
of our own. Young: see Known gaps below.

| Chip | Controller | esp-hal driver | esp-hal | Toolchain |
|---|---|---|---|---|
| ESP32 | TWAI (classic CAN, SJA1000-like), with errata | `twai` (unstable) | 1.2.3, crates.io | esp 1.97.0.0 |
| ESP32-S3 | TWAI (classic CAN, SJA1000-like) | `twai` (unstable) | 1.2.3, crates.io | esp 1.97.0.0 |
| ESP32-C6 | TWAI, two of them | `twai` (unstable) | 1.2.3, crates.io | Rust 1.100.0 |
| ESP32-C5 | CAN FD (CTU CAN FD core) | `canfd` (unstable) | main, pinned | Rust 1.100.0 |

Each channel confirms its transmissions: it implements our fork's
`ConfirmedTransmit` and `ReceiveEvents`, reporting each frame handed over once
its transmission ends, in the order handed over, among the frames received
and the changes of bus state. It also implements `BusStatus` and `Statistics`,
and on the C5 `Filterable`. Recovery from bus-off is the channel's
`auto_recover` option or its own `recover`. The ordering, the event queue and
the counts come from [can-common](https://github.com/aeolionics-rs/can-common).

## Layout

- `src/`: the library. One chip feature, `esp32`, `esp32s3`, `esp32c6` or `esp32c5`,
  picks its controller's backend (features `twai` and `canfd`, set by the chip
  features): `twai.rs` or `canfd.rs`, with `shared.rs` between them. Another
  chip with the classic TWAI is one more chip feature, once it has been run.
- `esp32/`, `esp32s3/`, `esp32c6/`, `esp32c5/`: one workspace per chip, each with a self-test binary
  that needs no bus and no transceiver: TX and RX on one pin (GPIO4 unless said otherwise, its
  halves taken with `split`) make a bus of one node, in self-test mode (S3, with self reception) or loopback
  self-test (C5). On the S3 the pin is `ESP_TWAI_SELFTEST_PIN` at build time, for `selftest` and
  `wait`: 7 on an AtomS3 Lite, where GPIO4 carries no frame (most likely its IR LED driver holds the
  line low).
- `esp32/`: `selftest` (on G26), `listen`, `abort`, `errata`, `busoff` (bus-off
  and `recover`, with no bus: TX G26, RX G27 not joined) and `busoff_rec` (the
  same, with noise driven on RX), and `events` (also in `esp32s3/` and `esp32c5/`: the
  error warning, bus errors and why a frame was given up, with no bus) for an M5Stack Core2 (the
  original, with an AXP192) with a CAN unit on its Grove port A (TX G32, RX
  G33; `ESP_TWAI_TX`, `ESP_TWAI_RX` otherwise). They set up the controller
  only: a board that needs more (the Core2's PMU has to turn on the 5 V of
  that port) is set up before they run.
- `esp32s3/src/bin/wait.rs`: the async wait (`AsyncReceiveEvents`), in self-test on the S3's
  self-test pin (`ESP_TWAI_SELFTEST_PIN`, as `selftest`), with a waker of its own
  that counts the interrupt's wakes: a wait with nothing queued is pending and dropped, one after a
  frame is woken by the interrupt and leaves the events to take, and `next_event` takes them.
- `esp32/src/bin/wait.rs`: the same three checks on the ESP32, in self-test with self reception
  on G26 (as `selftest`), then two aimed at the lost transmit interrupt (`INTR_LOST`), which the
  wait looks for each time it is polled: 100,000 frames, each handed over once the one before is
  reported, every event taken through the wait, which is polled once more if no wake comes in
  100 ms. It counts the reports that came only then and those that never came, and how long the
  reports took. The first run hears its frames back; the second, on a channel without self
  reception, doesn't, so that only the transmit interrupt can wake the wait.
- `esp32c6/`: programs for an M5Stack NanoC6 with a CAN unit on its Grove
  port (TX GPIO2, RX GPIO1; `ESP_TWAI_TX`, `ESP_TWAI_RX` at build time
  otherwise): `selftest` runs both controllers at once, each on a pin of its
  own (GPIO5, GPIO6); `listen` and `abort` (the S3's) on the bus with
  controller `ESP_TWAI_CONTROLLER` (0 by default); `both` puts one controller
  on the bus and self-tests the other, to show they stay apart.
- `esp32c5/src/bin/listen.rs`: listen-only on a classic bus at 250 kbit/s
  (87.5% sample point) through a transceiver, TX GPIO25 held recessive, RX
  GPIO26; prints the first frames, then a summary every five seconds.
- `esp32c5/src/bin/send.rs`: normal mode on that bus: per round, more
  frames than the buffers hold, the last taken aborted, the reports printed.
  Standard identifiers only (from 0x7A0).
- `esp32c5/src/bin/fd_listen.rs`: listen-only on an FD bus at 500 kbit/s and
  2 Mbit/s (87.5% and 75%), same pins, through a transceiver rated for it;
  alternately a channel of classic frames, which must deliver the classic
  frames and count each FD frame received and dropped, and one of `Frame`s,
  the control, which must deliver both. Each burst from another node is
  summarised a second after it ends.
- `check.sh [esp32|esp32s3|esp32c5|esp32c6]`: lints the library for each chip
  named (all of them by default), then lints and builds that chip's programs.
  CI runs it for all four: the C5 and C6 with Rust 1.100, the ESP32 and S3
  with the esp toolchain (1.97.0.0).

### Why two esp-hals

`canfd` is on esp-hal's main branch only, and main needs Rust 1.100. For the
S3 that means esp's 1.100.0.0 toolchain, whose Xtensa LLVM miscompiles
(espressif/llvm-project#139); the esp toolchain stays at 1.97.0.0 until that's
fixed. esp-hal 1.2.3 builds with 1.97 and has `twai`. So the library asks for
`esp-hal = "1.2"`, the S3 workspace takes 1.2.3 from crates.io, and the C5
workspace patches in main at a pinned commit (main still calls itself 1.2.0).
Each backend only ever compiles against its own chip's esp-hal.

clippy lints only a workspace's own packages, and the library is a path
dependency of both chip workspaces, so `check.sh` lints it from its own
directory, once per chip, with that chip's toolchain, target and esp-hal.

## Using it

```rust
static STATE: State<MyClock, 32> = State::new();

#[esp_hal::handler]
fn on_can() {
    STATE.on_interrupt();
}

// C5: esp-hal's driver, configured and with its pins, then the channel.
let can = CanFd::new(peripherals.TWAI0, Config::default())?.with_rx(rx).with_tx(tx);
let mut can = canfd::Can::new(can, &STATE, on_can, canfd::Options::default())?;

// S3 and C6: esp-hal's configuration (bit rate, mode, pins, filter), then the
// channel, told which controller the configuration was built for.
let config = TwaiConfiguration::new(peripherals.TWAI0, rx, tx, BaudRate::B250K, TwaiMode::Normal);
let mut can = twai::Can::new(config, twai::Controller::Twai0, &STATE, on_can, Options::default())?;
```

`MyClock` implements can-common's `Clock`; the self-tests use esp-hal's
`time::Instant`. The application's interrupt handler calls
`State::on_interrupt`, which stamps everything it takes in with the clock.

The channel has `new` and `release` only, not the `Config`, `start`, `stop`,
`reconfigure` and `reinitialize` of this repository's other drivers: esp-hal's
driver holds the configuration and starts the controller. To change it,
`release` the channel, which hands back esp-hal's driver still on the bus,
change it there, and build a new channel.

## What each backend does

**C5, CAN FD.** esp-hal's `canfd` has all a confirmed channel needs in its
public API: transmit buffer states (sent, failed, aborted), abort, buffer
priorities, and `listen` / `interrupts` / `clear_interrupts`.

- **Order.** The core sends the armed buffer of highest priority, the lowest
  numbered among equals, whatever order they were armed in. The channel gives
  the oldest unfinished frame the highest priority and each later one the
  next lower, raising them, oldest first, as older ones finish, so the order
  holds at every step. With eight priorities, up to eight frames (or the
  core's buffer count, if fewer) are in the controller at once.
- Received frames, FD and classic, with bit-rate switching and the error
  state indicator; remote frames.
- `Filterable`: up to three exact mask filters, each standard or extended;
  a fourth is an error, and the channel then accepts everything.
- **Retransmission.** `Can::new` sets the core to retransmit each frame until
  it's sent, as can-hal's `Failure::GaveUp` expects (single-shot or bus-off
  only). esp-hal's default limit is three, and the core counts a lost
  arbitration as an attempt: on a NMEA 2000 bus, a request to all for Product
  Information had every node answering at once, and the C5's device at 0x84
  got 1 of its 20 frames out. With no limit, all 20, after 95 lost
  arbitrations.

**ESP32, S3 and C6, TWAI.** esp-hal 1.2.3's blocking `twai` sends and receives
frames, but keeps the interrupts to itself (`listen` is on a private trait)
and doesn't report whether a transmission succeeded, nor abort one. The
backend reaches those through the controller's registers
(`esp_hal::peripherals::TWAI0::regs()`, and `TWAI1`'s on the C6, public under
`unstable`): it enables the interrupts and reads (so clears) their status,
reads the transmit status, and aborts. esp-hal's driver doesn't say which
controller it drives, so `Can::new` is told (`Controller`). The status and
command bits are read by position, as every classic TWAI has the SJA1000's
layout while the chips' PACs name the fields differently.

- **Aborts.** The controller marks the transmission complete on an abort
  whether or not the frame went, so a frame asked back is reported
  `Aborted(Confirmed)` only if the controller wasn't transmitting just before
  the abort and its buffer was free just after; otherwise
  `Aborted(Unconfirmed)`: it may yet win arbitration and go, or lose it and
  be dropped. On a busy bus, captured by another node, none of the frames
  reported `Confirmed` went, on the ESP32, the S3 and both of the C6's
  controllers.
- **The ESP32's errata** (ESP-IDF's `TWAI_LL_HAS_*`). esp-hal holds the
  receive error counter at 128 in listen-only mode, so the controller can't
  send dominant error bits there (`LOM_DOM`). The channel takes a frame
  outstanding with the transmit buffer free as finished, as a transmit
  interrupt can be lost when the interrupt register is read on the cycle it
  comes (`INTR_LOST`), and with a frame outstanding looks for that from
  `try_receive_event` too, as no interrupt comes then. A bus error in a
  received frame's data or CRC field (or an "other" error at its ACK
  delimiter) can spoil the next frame's data (`RX_FRAME`), and an overrun can
  leave the receive FIFO unrecoverable once its count reaches 64 (`RX_FIFO`):
  for both the channel resets the controller, as ESP-IDF does, saving and
  restoring the configuration and error counters a reset clears. It resets on
  such a bus error, on 62 frames counted, and on any overrun, as esp-hal 1.2.3
  doesn't see an overrun on the ESP32 (fixed on its main branch); a frame read
  as an overrun happens is dropped as possibly spoiled. A reset loses the
  frames in the FIFO (counted dropped) and cancels the frame being sent, which
  is sent again (or, asked back, reported `Aborted(Unconfirmed)`). Receive
  errors around going bus-off can leave the receive error counter non-zero,
  and recovery, which needs both counters at 0, then never finishes
  (`BUSOFF_REC`): `recover` clears it first, by writing the transmit error
  counter 0 and then 255, which takes the controller bus-off again. ESP-IDF
  does that on going bus-off, in its interrupt handler; here the counter was
  seen to rise again after that, so `recover` does it, just before the
  recovery starts. With noise driven on RX (the `busoff_rec` program), 60
  of 60 recoveries finished, 16 of them from a receive error counter of 8 to
  128, where without it one stalled within 8.

- One transmit buffer, so a capacity of one.
- A 64-byte receive FIFO, a handful of frames: the handler must run promptly.
- Self reception (`Options::with_self_reception`) for self-test mode.
- Not `Filterable`: the acceptance filter only changes in reset mode, off the
  bus, so it's set in esp-hal's configuration before the channel starts.

## Known gaps

- **On hardware:** the C5 self-test passed on an ESP32-C5-DevKitC-1 (rev v1.2)
  in loopback self-test on 2026-11-27: 70 frames (classic, and FD of 32 and
  64 bytes with bit-rate switching) handed over in bursts of five, all
  reported `Sent` in hand-over order and received in that order, with
  nothing dropped. The core has 4 transmit buffers, so the capacity is 4; the
  fifth of each burst was taken all the same, as the first had finished by
  then. On a real classic bus at 250 kbit/s (listen-only, through a CA-IS3050G
  transceiver unit), `listen` heard a standard, an extended, an empty, a
  remote and a short frame from another node, all correct, with no errors.
  In normal mode on that bus, `send` handed over six frames back to back each
  round: four taken (the core's four buffers), two refused `Full`; the last
  taken, aborted while it waited, was reported `Aborted(Confirmed)` after the
  three `Sent`, in hand-over order, with no errors. Another node's capture
  of the bus showed the three sent frames in that order every round, and
  never the aborted one or those refused. Not yet tried: the
  filters, bus-off and recovery.
- **The S3 on hardware:** on an AtomS3 Lite's CAN base (CA-IS3050G, TX
  GPIO5, RX GPIO6), on the same bus, 2026-11-27. `listen` heard another
  node's six test frames (standard, extended, empty, remote, short, full),
  all correct; it reads error passive throughout, as esp-hal holds the
  receive counter at 128 in listen-only mode. `send` in normal mode: of each
  burst of three, one taken and two refused `Full`; the abort came too late
  on an idle bus and the frame went (reported `Sent` then; since the abort
  measurements, `Aborted(Unconfirmed)`); then five frames handed
  over one at a time as each report freed the buffer, all `Sent` in order.
  Another node's capture showed the frames in that order every round and
  never those refused. No errors.
- **The ESP32 on hardware:** an M5Stack Core2 (ESP32 rev v3.0, AXP192) with a
  CA-IS3050G CAN unit on Grove port A, on the same bus, 2026-11-29. `selftest`
  passed; `listen` heard another node's frames, all of them, error passive as
  on the S3; `abort` under another node's flood of higher-priority frames: of
  the 92 frames reported `Aborted(Confirmed)`, none went; of 108 reported
  `Unconfirmed`, 105 went; every frame not aborted was sent and reported
  `Sent`. `errata`, listening for a minute to a
  flood of one payload from a node that makes bus errors, with interrupts
  held off for 60 ms every 2 s from 30 s on to overrun the FIFO: before the
  resets, 746 of 54,754 frames were corrupt (their bytes rotated) and after
  the first holds no flood frame came again, only garbage; with them, none
  of 93,101 was corrupt, and frames kept coming after every hold. `abort`
  under that flood: none of the 97 frames reported `Aborted(Confirmed)` went,
  every frame not aborted was sent and reported `Sent`, none twice.
  `busoff` passed, and `busoff_rec` as above.
- **The error events on hardware, 2026-11-29:** `events` passed on the ESP32 (the Core2), the
  S3 (an AtomS3 Lite, GPIO7 and 8) and the C5 (GPIO4 and 5). Bit errors to bus-off set the warning,
  went error passive and bus-off, and gave the frame up as `Failed(BusOff)`; after `recover`, error
  active and the warning cleared. Reported, every bus error matched one counted (the C5's core
  reports the errors after the first as form errors). With one pin and nobody acknowledging,
  acknowledgement errors and error passive, never bus-off. The handlers count 16 to 23 of the 32
  bus errors that bus-off takes, where ESP-IDF's counts them all (#40).
- **The C6 on hardware:** an M5Stack NanoC6 (ESP32-C6 rev v0.1) with a
  CA-IS3050G CAN unit on its Grove port, on the same bus, 2026-11-29.
  `selftest` ran both controllers at once, each hearing its own frames only.
  `listen` heard another node's frames, all of them. `abort`, under another
  node's flood of higher-priority frames, on each controller: of 100 frames
  aborted before they started, none went (99 and 100 reported
  `Aborted(Confirmed)`, the rest `Unconfirmed`); every frame not aborted was
  sent and reported `Sent`. `both`, each controller on the bus in turn with the
  other self-testing: 350 frames each, all reported sent, and neither heard
  the other's frames.
- **Found on the S3:** the TWAI's interrupt enables survive a chip reset. An
  interrupt left on by the program before fired as soon as the handler was
  bound, before the channel held the driver, and the handler, finding no
  driver, returned without reading (so clearing) it: an interrupt storm
  that starved the main thread. The channel now turns the interrupts off and
  clears them before binding its handler, and clears any that come while it
  holds no driver.
- **Timestamps** come from the `Clock` in the interrupt handler. The C5's core
  stamps received frames itself (`Frame::timestamp`) but not transmissions;
  using its stamps would need its counter mapped to the clock.
- **Order between sent and received** frames that finish between two
  interrupts is the handler's (transmissions first, then receptions), not the
  bus's. In loopback on the C5 a frame's own copy was sometimes received
  before its report: the core stores the looped-back frame before it marks
  the transmit buffer done, so one interrupt can find the frame received and
  the buffer still in progress.
- **Classic DLC 9 to 15** is sent as 8 on both: esp-hal's frames take a data
  frame's DLC from its length. The S3 keeps a received frame's DLC; the C5
  doesn't (esp-hal's frame gives the payload only).
- **An abort that ends in failure** on the C5 (the frame had started, then
  hit its retransmission limit) is reported `Aborted(Confirmed)`, though the
  frame was on the bus.
- **The async wait on hardware:** `wait` passed on the S3 (an AtomS3 Lite, GPIO7, 3 of 3) and on
  the ESP32 (the Core2, G26, 5 of 5, 2026-11-30). On the ESP32, each run of 100,000 frames had
  every report through the wait, none lost and none that came only when the wait was polled
  again: 216 to 314 µs from hand-over to report with self reception (one over 250 µs), 202 to
  233 µs without, for a frame of at most 190 µs. So the lost interrupt never showed, and the
  wait's check for it was never what ended a wait; with self reception, the frame heard back
  raises a receive interrupt as the transmission ends, and the handler takes a frame outstanding
  with the buffer free as sent either way.
- **Bus-off on the S3** ends the outstanding frame as given up. Whether the
  controller really drops it, or sends it after recovery, isn't checked.
- **esp-hal's own limits**: `canfd` isn't released, and both drivers are
  unstable. On the S3 the backend reaches past esp-hal's driver to its
  registers, which a merge into esp-hal would replace with a public API.

## Licence

MIT OR Apache-2.0, at your option.
