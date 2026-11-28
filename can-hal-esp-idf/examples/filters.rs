// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Acceptance filters, in self-test loopback (no other device needed; build with `ESP_TWAI_TX`
//! and `ESP_TWAI_RX` the same pin for no transceiver; on a bus, it sends standard frames and
//! extended ones only in J1939's Proprietary B range, PGNs 0xFF00 to 0xFF20). The TWAI takes filters only while stopped,
//! so they come from the configuration, or `Twai::set_filters` for the next start:
//!
//! - a masked range of extended identifiers, from the configuration: inside it passes, outside
//!   and standard frames don't;
//! - one more filter than the controller holds is refused;
//! - one standard identifier, set and restarted: it passes, its neighbour and extended frames
//!   don't;
//! - as many filters as the controller holds (three on the S31), each passing its own;
//! - none: everything passes.
//!
//! Logs a line per check and `filters: all passed`, or the failures.

use std::sync::Arc;
use std::time::Duration;

use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Filter, Outcome, ReceiveEvents};
use can_hal_esp_idf::{Config, ConfirmedChannel, FILTERS, Mode, TX_SLOTS, TooManyFilters};

mod common;

const BITRATE: u32 = 250_000;

/// Sends `frame`: it must be reported sent, and come back if and only if `passes`.
fn check(channel: &mut ConfirmedChannel, frame: &CanFrame, passes: bool) -> u32 {
    let id = match channel.try_transmit(frame) {
        Ok(id) => id,
        Err(e) => {
            log::error!("{frame:?}: transmit {e}");
            return 1;
        }
    };
    let (mut sent, mut heard) = (false, false);
    let deadline = std::time::Instant::now() + Duration::from_millis(500);
    while std::time::Instant::now() < deadline && !(sent && (heard || !passes)) {
        match channel.receive_event_timeout(Duration::from_millis(50)) {
            Ok(Some(Event::Received(r))) if r.frame() == frame => heard = true,
            Ok(Some(Event::Transmitted { id: done, outcome: Outcome::Sent(_) })) if done == id => sent = true,
            Ok(Some(Event::Received(r))) => {
                log::error!("{frame:?}: heard another frame, {:?}", r.frame());
                return 1;
            }
            Ok(Some(other)) => {
                log::error!("{frame:?}: {other:?}");
                return 1;
            }
            Ok(None) => {}
            Err(e) => {
                log::error!("{frame:?}: {e}");
                return 1;
            }
        }
    }
    // A frame that shouldn't pass: give it a moment to show up anyway.
    if !passes && let Ok(Some(Event::Received(r))) = channel.receive_event_timeout(Duration::from_millis(20)) {
        heard = r.frame() == frame;
    }
    let good = sent && heard == passes;
    if !good {
        log::error!("{frame:?}: sent {sent}, heard {heard}, should pass {passes}");
    }
    u32::from(!good)
}

fn standard(id: u16) -> CanFrame {
    CanFrame::new(CanId::new_standard(id).expect("11 bits"), &[1, 2, 3]).expect("3 bytes")
}

fn extended(id: u32) -> CanFrame {
    CanFrame::new(CanId::new_extended(id).expect("29 bits"), &[4, 5, 6]).expect("3 bytes")
}

/// Restarts the controller with the filters set since.
fn restart(twai: &can_hal_esp_idf::Twai) -> anyhow::Result<()> {
    twai.stop();
    twai.start(BITRATE, Mode::Loopback)?;
    Ok(())
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    log::info!("filters: the controller holds {FILTERS}");
    let range = Filter::new(CanId::new_extended(0x1CFF_0000).expect("29 bits"), 0x1FFF_FF00);
    let config = Config::default().with_filters(std::slice::from_ref(&range))?;
    let twai = Arc::new(common::twai_with(&config));
    twai.start(BITRATE, Mode::Loopback)?;
    let mut channel = ConfirmedChannel::new(twai.clone(), TX_SLOTS);
    let mut failures = 0;

    // A masked range of extended identifiers, from the configuration.
    failures += check(&mut channel, &extended(0x1CFF_0005), true);
    failures += check(&mut channel, &extended(0x1CFF_00FF), true);
    failures += check(&mut channel, &extended(0x1CFF_0105), false);
    failures += check(&mut channel, &standard(0x123), false);
    log::info!("range from the configuration: {failures} failures");

    // One more than the controller holds: refused.
    let too_many = vec![range.clone(); FILTERS + 1];
    if twai.set_filters(&too_many) != Err(TooManyFilters { given: FILTERS + 1 }) {
        log::error!("{} filters weren't refused", FILTERS + 1);
        failures += 1;
    }
    if Config::default().with_filters(&too_many).is_ok() {
        log::error!("{} filters weren't refused by the configuration", FILTERS + 1);
        failures += 1;
    }

    // One standard identifier, for the next start.
    twai.set_filters(&[Filter::new(CanId::new_standard(0x123).expect("11 bits"), 0x7FF)])?;
    restart(&twai)?;
    let before = failures;
    failures += check(&mut channel, &standard(0x123), true);
    failures += check(&mut channel, &standard(0x124), false);
    failures += check(&mut channel, &extended(0x1CFF_0005), false);
    log::info!("one standard identifier: {} failures", failures - before);

    // As many as the controller holds, each passing its own.
    let ids: Vec<u32> = (0..FILTERS).map(|n| 0x1CFF_1000 + u32::try_from(n).expect("a handful")).collect();
    let all: Vec<Filter> = ids.iter().map(|&id| Filter::new(CanId::new_extended(id).expect("29 bits"), 0x1FFF_FFFF)).collect();
    twai.set_filters(&all)?;
    restart(&twai)?;
    let before = failures;
    for &id in &ids {
        failures += check(&mut channel, &extended(id), true);
    }
    failures += check(&mut channel, &extended(0x1CFF_10FF), false);
    log::info!("{FILTERS} filters: {} failures", failures - before);

    // None: everything passes.
    twai.set_filters(&[])?;
    restart(&twai)?;
    let before = failures;
    failures += check(&mut channel, &standard(0x124), true);
    failures += check(&mut channel, &extended(0x1CFF_2000), true);
    log::info!("no filters: {} failures", failures - before);

    if failures == 0 {
        log::info!("filters: all passed");
    } else {
        log::error!("filters: {failures} failures");
    }
    loop {
        std::thread::sleep(Duration::from_secs(1));
    }
}
