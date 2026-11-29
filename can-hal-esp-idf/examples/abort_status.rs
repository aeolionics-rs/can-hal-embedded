// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Measures what the ESP32-S3's controller says of a frame it was asked to abort: its status
//! register just before and just after the abort (transmitting, buffer free, transmission
//! complete), and what the confirmed channel then reported. Another device has to keep the bus
//! busy with frames of higher priority (`cangen can0 -g 0 -i -e -I 1CFFF0FD -L 8 -D r`), and a
//! capture of the bus (`candump can0,1CFFF100:1FFFFF00`) says which of this one's frames went: each
//! carries its round in its first four bytes. Three cases, in turn:
//!
//! - `A`, aborted before it starts: handed over while another frame is on the wire, and aborted at
//!   once.
//! - `B`, aborted once it has started: handed over, and aborted as soon as the controller says it
//!   is transmitting (arbitration included, so it may yet lose and be retried).
//! - `C`, not aborted: the control.
//!
//! One line per round, then a summary of each case's status bits and reports. ESP32-S3 only.
//! CAN TX and RX on GPIO 5 and 6, as on M5Stack's Atomic CAN Base; set them with `ESP_TWAI_TX`
//! and `ESP_TWAI_RX` at build time.

#[cfg(not(esp_idf_soc_twai_fd_supported))]
mod common;

/// The FD controllers have other registers: this is for the ESP32-S3's.
#[cfg(esp_idf_soc_twai_fd_supported)]
fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    log::error!("abort_status is for the ESP32-S3's controller only");
}

#[cfg(not(esp_idf_soc_twai_fd_supported))]
fn main() -> anyhow::Result<()> {
    s3::main()
}

#[cfg(not(esp_idf_soc_twai_fd_supported))]
mod s3 {
    use std::collections::BTreeMap;
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use can_hal::{CanFrame, CanId, ConfirmedTransmit, Event, Outcome, ReceiveEvents};
    use can_hal_esp_idf::{ConfirmedChannel, Mode, now_us};
    use esp_idf_svc::sys::DR_REG_TWAI_BASE;

    use crate::common;

    /// The status register (`TWAI_STATUS_REG`), and in it: the transmit buffer free, the last
    /// transmission complete, and the controller transmitting.
    const STATUS: u32 = 0x08;
    const BUFFER_FREE: u32 = 1 << 2;
    const COMPLETE: u32 = 1 << 3;
    const TRANSMITTING: u32 = 1 << 5;
    /// How long after hearing a frame the next is surely on the wire, in microseconds.
    const INTO_THE_NEXT_US: u64 = 150;
    /// How long case `B` waits for its frame to start.
    const START_WITHIN_US: u64 = 20_000;
    const BASE_ID: u32 = 0x1CFF_F100;
    const ROUNDS_EACH: u32 = 100;
    /// How long to wait for a frame's report.
    const WAIT: Duration = Duration::from_secs(2);

    fn status() -> u32 {
        // SAFETY: a read of the status register, which has no side effects.
        unsafe { core::ptr::read_volatile((DR_REG_TWAI_BASE + STATUS) as *const u32) }
    }

    /// The three bits, as `ts tbs tcs` ones and noughts.
    fn bits(status: u32) -> String {
        let bit = |mask| u8::from(status & mask != 0);
        format!("ts{} tbs{} tcs{}", bit(TRANSMITTING), bit(BUFFER_FREE), bit(COMPLETE))
    }

    pub fn main() -> anyhow::Result<()> {
        esp_idf_svc::sys::link_patches();
        esp_idf_svc::log::EspLogger::initialize_default();
        std::thread::sleep(Duration::from_secs(3));
        let twai = Arc::new(common::twai());
        twai.start(250_000, Mode::Normal)?;
        // One at a time: only the frame in the controller's buffer can be taken back.
        let mut channel = ConfirmedChannel::new(twai.clone(), 1);
        // Per case, (status after the abort, report) to how many.
        let mut seen: BTreeMap<(char, String, String), u32> = BTreeMap::new();
        for round in 0..3 * ROUNDS_EACH {
            let case = ['A', 'B', 'C'][(round % 3) as usize];
            // Hear a frame: the bus is in use.
            while !matches!(channel.receive_event_timeout(Duration::from_secs(1))?, Some(Event::Received(_))) {}
            let heard = now_us();
            while now_us() - heard < INTO_THE_NEXT_US {}
            let id = CanId::new_extended(BASE_ID | (0xA0 + 0x10 * (round % 3))).expect("a 29-bit identifier");
            let frame = CanFrame::new(id, &round.to_le_bytes()).expect("4 bytes");
            let handed = channel.try_transmit(&frame).map_err(|e| anyhow::anyhow!("round {round}: {e}"))?;
            let (before, after) = match case {
                'A' => {
                    let before = status();
                    channel.abort(handed).map_err(|e| anyhow::anyhow!("round {round}: {e}"))?;
                    (before, status())
                }
                'B' => {
                    let since = now_us();
                    while status() & TRANSMITTING == 0 && now_us() - since < START_WITHIN_US {}
                    let before = status();
                    channel.abort(handed).map_err(|e| anyhow::anyhow!("round {round}: {e}"))?;
                    (before, status())
                }
                _ => {
                    let now = status();
                    (now, now)
                }
            };
            // Arbitration lost and bus errors from the abort to the report.
            let counted = twai.status();
            let until = Instant::now() + WAIT;
            let outcome = loop {
                let left = until.saturating_duration_since(Instant::now());
                anyhow::ensure!(!left.is_zero(), "round {round}: no word of the frame: {:?}", twai.status());
                if let Some(Event::Transmitted { id, outcome }) = channel.receive_event_timeout(left)?
                    && id == handed
                {
                    break outcome;
                }
            };
            let report = match outcome {
                Outcome::Sent(_) => "Sent".to_owned(),
                other => format!("{other:?}"),
            };
            let now = twai.status();
            let lost = now.arbitration_lost - counted.arbitration_lost;
            let errors = now.bus_errors.unwrap_or(0).saturating_sub(counted.bus_errors.unwrap_or(0));
            log::info!("round {round} {case}: before {} after {} -> {report}; arbitration lost {lost}, bus errors {errors}", bits(before), bits(after));
            *seen.entry((case, bits(after), report)).or_default() += 1;
        }
        for ((case, after, report), count) in &seen {
            log::info!("summary {case}: after the abort {after}, reported {report}: {count}");
        }
        log::info!("done: {} rounds; {:?}", 3 * ROUNDS_EACH, twai.status());
        loop {
            std::thread::sleep(Duration::from_secs(5));
        }
    }
}
