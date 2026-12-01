// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks the controller on a real bus with other devices on it, in stages. First it only listens,
//! which can't disturb the bus, to show its receive wiring and bit rate are right. Then it restarts the
//! controller again and again, to see how it comes up. Then it joins in:
//! acknowledging, and sending a frame every 50 ms with a count in its first bytes, for another device
//! to check nothing is lost (`candump can0,1CFFF2F0:1FFFFFFF`). Another device sending its own count
//! (`cangen can0 -g 50 -e -I 1CFFF3F1 -L 8 -D i`) is checked here. It logs what it heard, and leaves the
//! bus. It listens on the controller itself, and joins in through the confirmed channel. CAN TX and RX
//! on GPIO 5 and 6, as on M5Stack's Atomic CAN Base; set them with `ESP_TWAI_TX` and `ESP_TWAI_RX` at
//! build time.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::time::Duration;

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents};
use can_hal_esp_idf::{Config, ConfirmedChannel, Mode, Received, State, TX_SLOTS, now_us};

mod common;

/// The stages' lengths.
const LISTEN: Duration = Duration::from_secs(5);
const JOIN: Duration = Duration::from_secs(30);
const SEND_EVERY_US: u64 = 50_000;
const RESTARTS: u32 = 100;
/// The frames this sends, and those it checks. Proprietary, from addresses nothing should be using.
const SENDS: u32 = 0x1CFF_F2F0;
const CHECKS: u32 = 0x1CFF_F3F1;
/// Frames of one fixed content sent back to back, so each takes the bus the same time: how their times
/// differ is how far the times can be trusted
/// (`cangen can0 -g 0 -n 100 -e -I 1CFFF3F2 -L 8 -D 1122334455667788`).
const BURSTS: u32 = 0x1CFF_F3F2;
/// Above this, two of those aren't back to back.
const BACK_TO_BACK_US: u64 = 1_000;

/// How the frames' times look.
#[derive(Debug, Default)]
struct Times {
    /// From a frame's time to reading it here: the least of each 10 s, whose drift is the timer's
    /// against `esp_timer`, and the most.
    least_lag_us: Vec<u64>,
    most_lag_us: u64,
    window_ends: u64,
    /// Times between frames back to back, and how many of each: longer ones have another device's
    /// frame between them.
    last_burst: Option<u64>,
    burst_gaps_us: BTreeMap<u64, u32>,
}

impl Times {
    fn take(&mut self, id: u32, at_us: u64) {
        let now = now_us();
        let lag = now.saturating_sub(at_us);
        if now >= self.window_ends {
            self.window_ends = now + 10_000_000;
            self.least_lag_us.push(u64::MAX);
        }
        if let Some(least) = self.least_lag_us.last_mut() {
            *least = (*least).min(lag);
        }
        self.most_lag_us = self.most_lag_us.max(lag);
        if id == BURSTS {
            if let Some(last) = self.last_burst
                && at_us - last < BACK_TO_BACK_US
            {
                *self.burst_gaps_us.entry(at_us - last).or_default() += 1;
            }
            self.last_burst = Some(at_us);
        }
    }
}

/// What a stage heard.
#[derive(Debug, Default)]
struct Heard {
    frames: u32,
    /// Those of [`CHECKS`], and how many of their counts were missing between them.
    checked: u32,
    missing: u32,
    last_count: Option<u8>,
    sources: BTreeSet<u8>,
}

impl Heard {
    fn take(&mut self, id: u32, data: &[u8]) {
        self.frames += 1;
        self.sources.insert(id.to_le_bytes()[0]);
        if id == CHECKS
            && let Some(&count) = data.first()
        {
            self.checked += 1;
            if let Some(last) = self.last_count {
                self.missing += u32::from(count.wrapping_sub(last).wrapping_sub(1));
            }
            self.last_count = Some(count);
        }
    }
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai_with(Config::new(250_000).with_mode(Mode::ListenOnly)));
    twai.start()?;

    log::info!("listening for {LISTEN:?}");
    let mut heard = Heard::default();
    let end = now_us() + u64::try_from(LISTEN.as_micros())?;
    while now_us() < end {
        if let Some(Received::Frame { frame, at_us }) = twai.recv(Duration::from_millis(100)) {
            if heard.frames < 3 {
                log::info!("heard {frame:?} at {at_us} µs");
            }
            heard.take(frame.id(), frame.data());
        }
    }
    log::info!("listening: {} frames, from {:02X?}", heard.frames, heard.sources);
    log::info!("{:?}", twai.status());
    anyhow::ensure!(heard.frames > 0, "heard nothing: not joining the bus, see the pins example");

    // How the driver finds the controller the moment it starts, as a firmware may send at once: it
    // refuses a frame while it says bus-off.
    let mut not_active = 0;
    for restart in 0..RESTARTS {
        let mode = if restart % 2 == 0 { Mode::Normal } else { Mode::ListenOnly };
        twai.reconfigure(Config::new(250_000).with_mode(mode))?;
        twai.start()?;
        let state = twai.status().state;
        if state != Some(State::Active) {
            not_active += 1;
            log::warn!("restart {restart} ({mode:?}) found it {state:?}");
        }
    }
    log::info!("{RESTARTS} restarts, {not_active} not active at once");
    twai.reconfigure(Config::new(250_000))?;
    twai.start()?;
    log::info!("on the bus for {JOIN:?}");
    let mut heard = Heard::default();
    let mut times = Times::default();
    // From here only the channel reads the controller.
    let mut channel = ConfirmedChannel::new(twai.clone(), TX_SLOTS);
    let (mut sent, mut count) = (0_u32, 0_u32);
    let mut next = now_us();
    let end = now_us() + u64::try_from(JOIN.as_micros())?;
    while now_us() < end {
        if now_us() >= next {
            next += SEND_EVERY_US;
            let id = CanId::new_extended(SENDS).expect("a 29-bit identifier");
            let frame = CanFrame::new(id, &count.to_be_bytes()).expect("4 bytes");
            count += 1;
            if let Err(e) = channel.try_transmit(&frame) {
                log::warn!("not sent: {e}");
            }
        }
        match channel.receive_event_timeout(Duration::from_millis(5))? {
            Some(Event::Received(received)) => {
                let (id, at) = (received.frame().id().raw(), *received.timestamp());
                times.take(id, u64::try_from(at.as_micros()).unwrap_or(u64::MAX));
                heard.take(id, received.frame().data());
            }
            Some(Event::Transmitted { outcome: Outcome::Sent(_), .. }) => sent += 1,
            Some(Event::Transmitted { outcome, .. }) => log::warn!("a frame: {outcome:?}"),
            Some(Event::BusStateChanged(state)) => log::warn!("the bus state is now {state:?}"),
            Some(other) => log::info!("{other:?}"),
            None => {}
        }
    }
    log::info!("on the bus: gave {count}, sent {sent}; {} frames heard, from {:02X?}", heard.frames, heard.sources);
    log::info!("counts checked {}, missing {}", heard.checked, heard.missing);
    log::info!("{times:?}");
    log::info!("{:?}", twai.status());
    // The last of the controller: stopped as it is dropped.
    drop(channel);
    drop(twai);
    log::info!("off the bus");
    Ok(())
}
