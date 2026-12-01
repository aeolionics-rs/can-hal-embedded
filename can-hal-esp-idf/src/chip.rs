// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The controller's registers, for what the driver has no call for. They differ by controller, as
//! ESP-IDF names them: `twai`, or `twaifd` on the chips with the FD controller. That says what is
//! compiled, not the frames on the bus. The interrupt handlers use these functions, so they are
//! inlined, as the handlers must not call into flash.

#[cfg(not(esp_idf_soc_twai_fd_supported))]
pub use twai::TX_BUFFERS;
#[cfg(not(esp_idf_soc_twai_fd_supported))]
pub(crate) use twai::{TIMING, abort, after_read};
#[cfg(esp_idf_soc_twai_fd_supported)]
pub use twaifd::TX_BUFFERS;
#[cfg(esp_idf_soc_twai_fd_supported)]
pub(crate) use twaifd::{STAMPS_HZ, TIMING, abort, after_read, log_hardware};

/// The ESP32-S3's controller (ESP32-S3 TRM): one, with a receive FIFO of 64 bytes. The other chips
/// with this kind, such as the C6 and P4, have more than one and aren't tried.
#[cfg(not(esp_idf_soc_twai_fd_supported))]
mod twai {
    use core::ptr;

    use esp_idf_svc::sys::DR_REG_TWAI_BASE;

    use can_common::timing::Limits;

    use crate::timing::Timing;

    /// The bit timing's limits (`hal/twai_ll.h`): an even prescaler up to 16384, no propagation
    /// segment of its own (it is counted in segment 1), and the 80 MHz APB clock, ESP-IDF's default
    /// source.
    pub(crate) const TIMING: Timing = Timing {
        limits: Limits {
            prescaler: 16384 / 2,
            seg1: 16,
            seg2: 8,
            sjw: 4,
        },
        clock_hz: 80_000_000 / 2,
        prescaler_step: 2,
        prop_max: 0,
        phase1_max: 16,
    };

    /// The command register, and in it the bit that aborts a transmission that hasn't started
    /// (`TWAI_CMD_REG`).
    const COMMAND: u32 = 0x04;
    const COMMAND_ABORT: u32 = 1 << 1;
    /// The status register (`TWAI_STATUS_REG`), and in it the bits that say the transmit buffer is
    /// free, that the controller is transmitting (arbitration included), and that marks the frame
    /// at the head of the receive FIFO as one that overran it; and the count of frames in the FIFO.
    const STATUS: u32 = 0x08;
    const STATUS_TX_BUFFER_FREE: u32 = 1 << 2;
    const STATUS_TRANSMITTING: u32 = 1 << 5;
    const STATUS_MISS: u32 = 1 << 8;
    const RX_MESSAGE_COUNT: u32 = 0x74;

    /// How many frames the controller can hold to send.
    pub const TX_BUFFERS: usize = 1;

    /// Aborts the frame in the transmit buffer, unless it has started, and returns whether it is
    /// sure the frame was withdrawn before it started: the controller wasn't transmitting just
    /// before the abort, and its buffer was free just after. The controller marks the transmission
    /// complete on an abort whether or not the frame went, so that is all it says: on a busy bus,
    /// none of the frames this said were withdrawn went, while of the rest most went and some lost
    /// arbitration and didn't. A buffer free before the abort holds no frame to abort.
    pub(crate) fn abort() -> bool {
        // SAFETY: reads of the status register, which have no side effects.
        let status = || unsafe { ptr::read_volatile((DR_REG_TWAI_BASE + STATUS) as *const u32) };
        let before = status();
        if before & STATUS_TX_BUFFER_FREE != 0 {
            return false;
        }
        // SAFETY: a write to the command register. The register is write-only and each bit a
        // command, so it disturbs none the driver gives.
        unsafe { ptr::write_volatile((DR_REG_TWAI_BASE + COMMAND) as *mut u32, COMMAND_ABORT) };
        before & STATUS_TRANSMITTING == 0 && status() & STATUS_TX_BUFFER_FREE != 0
    }

    /// With a frame just read from the receive FIFO: whether the next is one the FIFO had no room
    /// for, which the driver releases without a word, and how many frames wait.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[inline(always)]
    pub(crate) fn after_read() -> (bool, usize) {
        // SAFETY: reads of the status and message-count registers, which have no side effects.
        let (status, waiting) = unsafe { (ptr::read_volatile((DR_REG_TWAI_BASE + STATUS) as *const u32), ptr::read_volatile((DR_REG_TWAI_BASE + RX_MESSAGE_COUNT) as *const u32)) };
        (status & STATUS_MISS != 0, (waiting & 0x7F) as usize)
    }
}

/// The FD controllers (`soc/twaifd_reg.h`). The ESP32-S31 has two, and the driver doesn't say which
/// a node got: it gives the first free, so these are the first's, and a firmware has one
/// [`Twai`](crate::Twai). Run on the S31 only; the C5's are at the same offsets by ESP-IDF's headers.
#[cfg(esp_idf_soc_twai_fd_supported)]
mod twaifd {
    use core::ptr;

    #[cfg(esp32c5)]
    use esp_idf_svc::sys::DR_REG_TWAI0_BASE as BASE;
    #[cfg(esp32s31)]
    use esp_idf_svc::sys::DR_REG_TWAIFD0_BASE as BASE;

    use can_common::timing::Limits;

    use crate::timing::Timing;

    /// The nominal bit timing's limits (`hal/twaifd_ll.h`, the widths in `soc/twaifd_reg.h`): a
    /// prescaler up to 255, a propagation segment up to 127 and phase 1 up to 63, so 190 before the
    /// sample point; and ESP-IDF's default source: 80 MHz on both, the C5's `PLL_F80M` and the
    /// S31's `REF_F80M`.
    pub(crate) const TIMING: Timing = Timing {
        limits: Limits {
            prescaler: 0xFF,
            seg1: 0x7F + 0x3F,
            seg2: 0x3F,
            sjw: 0x1F,
        },
        clock_hz: 80_000_000,
        prescaler_step: 1,
        prop_max: 0x7F,
        phase1_max: 0x3F,
    };

    /// How many frames the controller can hold to send, as [`log_hardware`] reads on the S31.
    pub const TX_BUFFERS: usize = 4;

    /// How fast the timer that times received frames runs: so its count is in microseconds.
    pub(crate) const STAMPS_HZ: u32 = 1_000_000;

    /// `TWAIFD_STATUS_REG`, and in it the flag that the receive buffer overran.
    const STATUS: u32 = 0x08;
    const STATUS_OVERRUN: u32 = 1 << 1;
    /// `TWAIFD_COMMAND_REG`, and in it the bit that clears that flag.
    const COMMAND: u32 = 0x0C;
    const COMMAND_CLEAR_OVERRUN: u32 = 1 << 3;
    /// `TWAIFD_RX_MEM_INFO_REG`: the receive buffer's size, in words.
    const RX_MEM_INFO: u32 = 0x60;
    const RX_BUFFER_WORDS: u32 = 0x1FFF;
    /// `TWAIFD_RX_STATUS_RX_SETTINGS_REG`: how many frames the receive buffer holds.
    const RX_STATUS: u32 = 0x68;
    const RX_FRAMES_SHIFT: u32 = 4;
    const RX_FRAMES: u32 = 0x7FF;
    /// `TWAIFD_TX_COMMAND_TXTB_INFO_REG`: a command and the buffers it is for, and how many there are.
    const TX_COMMAND: u32 = 0x74;
    const TX_COMMAND_ABORT: u32 = 1 << 2;
    const TX_BUFFER_0: u32 = 1 << 8;
    const TX_BUFFER_COUNT_SHIFT: u32 = 16;
    const TX_BUFFER_COUNT: u32 = 0xF;

    /// Aborts the frame in the first transmit buffer, unless it has started: a frame sent one at a
    /// time always goes there, as the driver gives a controller with nothing to do its first buffer.
    /// Returns `false`: this controller says itself whether an aborted frame went.
    pub(crate) fn abort() -> bool {
        // SAFETY: a write to the transmit command register, a command to one buffer and no other.
        // The controller ignores it if the buffer isn't waiting to send.
        unsafe { ptr::write_volatile((BASE + TX_COMMAND) as *mut u32, TX_COMMAND_ABORT | TX_BUFFER_0) };
        false
    }

    /// With a frame just read from the receive buffer: whether it overran since the last call, and
    /// how many frames wait. It doesn't say how many were lost, so an overrun counts as one.
    #[expect(clippy::inline_always, reason = "the interrupt handlers use it, and must not call into flash")]
    #[inline(always)]
    pub(crate) fn after_read() -> (bool, usize) {
        // SAFETY: reads of the status and receive status registers, which have no side effects.
        let (status, rx_status) = unsafe { (ptr::read_volatile((BASE + STATUS) as *const u32), ptr::read_volatile((BASE + RX_STATUS) as *const u32)) };
        let overran = status & STATUS_OVERRUN != 0;
        if overran {
            // SAFETY: a write to the command register, each bit a command: this one and no other.
            // The driver leaves the flag set.
            unsafe { ptr::write_volatile((BASE + COMMAND) as *mut u32, COMMAND_CLEAR_OVERRUN) };
        }
        (overran, ((rx_status >> RX_FRAMES_SHIFT) & RX_FRAMES) as usize)
    }

    /// Logs what this controller has, which the chip says rather than its documents.
    pub(crate) fn log_hardware() {
        // SAFETY: reads of registers with no side effects, the node started and its clock on.
        let (tx, rx) = unsafe { (ptr::read_volatile((BASE + TX_COMMAND) as *const u32), ptr::read_volatile((BASE + RX_MEM_INFO) as *const u32)) };
        log::info!("the controller has {} transmit buffers and a receive buffer of {} bytes", (tx >> TX_BUFFER_COUNT_SHIFT) & TX_BUFFER_COUNT, (rx & RX_BUFFER_WORDS) * 4);
    }
}
