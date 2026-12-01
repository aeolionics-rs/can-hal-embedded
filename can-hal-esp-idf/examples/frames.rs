// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Checks classic frames' DLCs, which ISO 11898-1 lets be 9 to 15 for 8 bytes: the frame type's
//! rules, the frames to and from can-hal's, and the controller sending and hearing every data and
//! remote DLC (0 to 15) in self-test loopback, needing no other device. Loopback still drives a
//! bus it is wired to, so a candump there (`candump -8`) shows what went on the wire: standard id
//! 0x7A0, which NMEA 2000 devices ignore. CAN TX and RX on GPIO 5 and 6, as on M5Stack's Atomic
//! CAN Base; set them with `ESP_TWAI_TX` and `ESP_TWAI_RX` at build time.

use std::sync::Arc;
use std::time::{Duration, Instant};

use can_hal::{CanFrame, ConfirmedTransmit, Event, Outcome, ReceiveEvents, TryTransmitError};
use can_hal_esp_idf::{Config, ConfirmedChannel, FD_BRS, Frame, Kind, Mode, TX_SLOTS, Twai};

mod common;

/// The identifier sent in loopback, standard.
const ID: u32 = 0x7A0;
/// How long the loopback may take, all told.
const LIMIT: Duration = Duration::from_secs(2);
const DATA: [u8; 8] = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];

fn check(ok: bool, what: &str) -> anyhow::Result<()> {
    if ok { Ok(()) } else { anyhow::bail!("{what}") }
}

/// A data frame for each DLC from 0 to 15, then a remote frame for each.
fn every_dlc() -> Vec<Frame> {
    let data = (0..=15).map(|dlc: u8| Frame::new_with_dlc(ID, false, &DATA[..usize::from(dlc.min(8))], dlc));
    let remote = (0..=15).map(|dlc| Frame::new_remote(ID, false, dlc));
    data.chain(remote).map(|frame| frame.expect("a classic frame")).collect()
}

/// What a frame is made of: its DLC, its length and its data.
fn rules() -> anyhow::Result<String> {
    let short = Frame::new(0x123, false, &[1, 2, 3]).expect("3 bytes");
    check(short.dlc() == 3 && short.len() == 3, "a frame's DLC is its length")?;
    check(Frame::new_with_dlc(0x123, false, &[1, 2, 3], 3) == Some(short), "new_with_dlc with its length is new")?;
    for dlc in 9..=15 {
        let frame = Frame::new_with_dlc(0x1DF0_1180, true, &DATA, dlc).expect("8 bytes");
        check(frame.dlc() == dlc && frame.len() == 8 && frame.data() == DATA, "a DLC over 8 carries 8 bytes")?;
    }
    check(Frame::new_with_dlc(0x1DF0_1180, true, &DATA, 12) != Frame::new(0x1DF0_1180, true, &DATA), "the DLC tells frames apart")?;
    check(Frame::new_with_dlc(0x1DF0_1180, true, &DATA[..7], 9).is_none(), "a DLC over 8 needs 8 bytes")?;
    check(Frame::new_with_dlc(0x1DF0_1180, true, &DATA, 16).is_none(), "a DLC is 15 at most")?;
    let remote = Frame::new_remote(0x18EA_FFFE, true, 12).expect("a remote frame");
    check(remote.kind() == Kind::Remote && remote.dlc() == 12 && remote.len() == 8 && remote.data().is_empty(), "a remote frame asks with its DLC")?;
    check(Frame::new_remote(0x18EA_FFFE, true, 16).is_none(), "a remote DLC is 15 at most")?;
    check(Frame::new_fd(0x100, false, FD_BRS, &[0; 24]).expect("24 bytes").dlc() == 12, "an FD frame's DLC is its length's")?;
    Ok("DLCs, lengths and data as they should be".into())
}

/// Data and remote frames, DLCs over 8 among them, to can-hal's frames and back unchanged.
fn conversions() -> anyhow::Result<String> {
    let frames = every_dlc();
    for frame in &frames {
        let can = CanFrame::try_from(frame).map_err(|()| anyhow::anyhow!("{frame:?} isn't a CanFrame"))?;
        check(can.is_remote_frame() == (frame.kind() == Kind::Remote) && can.dlc() == usize::from(frame.dlc()), "can-hal's frame has its kind and DLC")?;
        check(Frame::from(&can) == *frame, "back from can-hal's frame unchanged")?;
    }
    let fd = Frame::new_fd(0x100, false, 0, &[0; 12]).expect("12 bytes");
    check(CanFrame::try_from(&fd).is_err(), "an FD frame is no CanFrame")?;
    Ok(format!("{} frames there and back", frames.len()))
}

/// Every data and remote DLC sent in self-test loopback through the confirmed channel, and heard
/// back as it went.
fn sent_and_heard(twai: &Arc<Twai>) -> anyhow::Result<String> {
    let frames: Vec<CanFrame> = every_dlc().iter().map(CanFrame::try_from).collect::<Result<_, ()>>().map_err(|()| anyhow::anyhow!("a classic frame that isn't a CanFrame"))?;
    let mut channel = ConfirmedChannel::new(twai.clone(), TX_SLOTS);
    let (mut next, mut reported, mut heard) = (0, 0, Vec::new());
    let until = Instant::now() + LIMIT;
    while heard.len() < frames.len() || reported < frames.len() {
        while next < frames.len() {
            match channel.try_transmit(&frames[next]) {
                Ok(_) => next += 1,
                Err(TryTransmitError::Full) => break,
                Err(e) => anyhow::bail!("frame {next}: {e}"),
            }
        }
        let left = until.saturating_duration_since(Instant::now());
        check(!left.is_zero(), &format!("heard {} and {reported} reported of {} frames", heard.len(), frames.len()))?;
        match channel.receive_event_timeout(left)? {
            Some(Event::Received(received)) if received.frame().id().is_standard() && received.frame().id().raw() == ID => {
                heard.push(received.into_frame());
            }
            Some(Event::Transmitted { outcome: Outcome::Sent(_), .. }) => reported += 1,
            Some(Event::Transmitted { outcome, .. }) => anyhow::bail!("a frame: {outcome:?}"),
            _ => {}
        }
    }
    for (sent, heard) in frames.iter().zip(&heard) {
        check(sent == heard, &format!("sent {sent:?}, heard {heard:?}"))?;
    }
    Ok(format!("{} frames, DLCs 0 to 15, data and remote, sent and heard as they went", frames.len()))
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let twai = Arc::new(common::twai_with(Config::new(250_000).with_mode(Mode::Loopback)));
    twai.start()?;
    let results = [("1. the frame's rules", rules()), ("2. to and from can-hal", conversions()), ("3. sent and heard in loopback", sent_and_heard(&twai))];
    let mut failed = 0;
    for (name, result) in &results {
        match result {
            Ok(said) => log::info!("PASS {name}: {said}"),
            Err(e) => {
                failed += 1;
                log::error!("FAIL {name}: {e:#}");
            }
        }
    }
    log::info!("done: {} of {} passed", results.len() - failed, results.len());
    Ok(())
}
