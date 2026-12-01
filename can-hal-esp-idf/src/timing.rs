// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The bit timing a node starts with: can-common's solver, at ESP-IDF's sample points.
//!
//! ESP-IDF 6.1 (`twai_node_timing_calc_param`) lets the controller resynchronise by half of phase
//! segment 2. On the S3 at 250 kbit/s that is a jump of one quantum, 200 ns: too little to follow
//! edges that arrive late, and on a bus with other nodes' edges slowed it flagged about one frame in
//! 300 that the rest of the bus had taken, each sent again. The solver gives the most quanta that
//! reach the sample point and a jump as wide as phase segment 2, within the controller's limit, as
//! the other drivers on it do. The sample points stay ESP-IDF's: 87.5% below 500 kbit/s, 80% below
//! 800 kbit/s and 75% above.

use can_common::timing::Limits;
use esp_idf_svc::sys::twai_timing_advanced_config_t;

/// What a controller's timing can be set to, as ESP-IDF's `hal/*_ll.h` say, and the clock it runs
/// from, ESP-IDF's default source.
pub(crate) struct Timing {
    /// The fields' limits, `seg1` being propagation and phase 1 together, and the prescaler's
    /// divided by `prescaler_step`.
    pub limits: Limits,
    /// The clock, divided by `prescaler_step`.
    pub clock_hz: u32,
    /// What the prescaler must be a multiple of: 2 where it must be even. The solver is given the
    /// clock and the prescaler's limit divided by it, and its prescaler multiplied back, the same
    /// quantum.
    pub prescaler_step: u32,
    /// The longest propagation segment, the rest of `seg1` being phase 1.
    pub prop_max: u16,
    /// The longest phase 1.
    pub phase1_max: u16,
}

/// The timing for `bitrate`, or `None` if the controller can't run it exactly, when ESP-IDF's own
/// choice stands.
pub(crate) fn for_bitrate(bitrate: u32, timing: &Timing) -> Option<twai_timing_advanced_config_t> {
    let sample_point = if bitrate >= 800_000 {
        750
    } else if bitrate >= 500_000 {
        800
    } else {
        875
    };
    let segments = timing.limits.solve(timing.clock_hz, bitrate, sample_point)?;
    // Phase 1 three quarters of seg1, as ESP-IDF splits it, within its limit; the rest propagation.
    let phase1 = (segments.seg1 * 3 / 4).clamp(segments.seg1.saturating_sub(timing.prop_max), timing.phase1_max);
    Some(twai_timing_advanced_config_t {
        brp: u32::from(segments.prescaler) * timing.prescaler_step,
        prop_seg: u8::try_from(segments.seg1 - phase1).ok()?,
        tseg_1: u8::try_from(phase1).ok()?,
        tseg_2: u8::try_from(segments.seg2).ok()?,
        sjw: u8::try_from(segments.sjw).ok()?,
        ssp_offset: 0,
    })
}
