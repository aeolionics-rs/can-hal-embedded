// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The bit timing a node starts with: ESP-IDF's, but for the sync jump width.
//!
//! ESP-IDF 6.1 (`twai_node_timing_calc_param`) takes the smallest prescaler that gives a whole
//! number of quanta the controller can hold, samples at 87.5% below 500 kbit/s, 80% below 800 kbit/s
//! and 75% above, and lets the controller resynchronise by half of phase segment 2. On the S3 at
//! 250 kbit/s that is 20 quanta and a jump of one, 200 ns: too little to follow edges that arrive
//! late, and on a bus with other nodes' edges slowed it flagged about one frame in 300 that the rest
//! of the bus had taken, each sent again. A jump of three, phase segment 2 whole, flagged none.
//! So this makes the same choices but the last: the jump as wide as phase segment 2, within the
//! controller's limit.

use esp_idf_svc::sys::twai_timing_advanced_config_t;

/// What a controller's timing can be set to, as ESP-IDF's `hal/*_ll.h` say, and the clock it runs
/// from, ESP-IDF's default source.
pub(crate) struct Limits {
    pub source_hz: u32,
    pub brp_min: u32,
    pub brp_max: u32,
    /// 2 where the prescaler must be even.
    pub brp_step: usize,
    pub prop_max: u32,
    pub tseg1_min: u32,
    pub tseg1_max: u32,
    pub tseg2_min: u32,
    pub tseg2_max: u32,
    pub sjw_max: u32,
}

/// The timing for `bitrate`, or `None` if the controller can't run it exactly, when ESP-IDF's own
/// choice stands.
pub(crate) fn for_bitrate(bitrate: u32, limits: &Limits) -> Option<twai_timing_advanced_config_t> {
    if bitrate == 0 {
        return None;
    }
    let total = (limits.source_hz + bitrate / 2) / bitrate;
    let most = limits.tseg1_max + limits.tseg2_max + limits.prop_max + 1;
    let least = limits.tseg1_min + limits.tseg2_min + 1;
    let (brp, quanta) = (limits.brp_min..=limits.brp_max)
        .step_by(limits.brp_step)
        .map(|brp| (brp, total / brp))
        .find(|&(brp, quanta)| quanta * brp == total && (least..=most).contains(&quanta))?;
    let sample_permill = if bitrate >= 800_000 {
        750
    } else if bitrate >= 500_000 {
        800
    } else {
        875
    };
    let before_sample = (quanta * sample_permill / 1000).saturating_sub(1).clamp(limits.tseg1_min, limits.tseg1_max + limits.prop_max);
    let phase2 = quanta.saturating_sub(before_sample + 1).clamp(limits.tseg2_min, limits.tseg2_max);
    let phase1 = (before_sample * 3 / 4).clamp(limits.tseg1_min, limits.tseg1_max);
    let prop = before_sample - phase1;
    if limits.source_hz / (brp * (prop + phase1 + phase2 + 1)) != bitrate {
        return None;
    }
    Some(twai_timing_advanced_config_t {
        brp,
        prop_seg: u8::try_from(prop).ok()?,
        tseg_1: u8::try_from(phase1).ok()?,
        tseg_2: u8::try_from(phase2).ok()?,
        sjw: u8::try_from(phase2.min(limits.sjw_max)).ok()?,
        ssp_offset: 0,
    })
}
