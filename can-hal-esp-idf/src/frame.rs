// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! A CAN frame as the controller sends and receives it: classic or FD, standard or extended,
//! data or remote. Sized for CAN FD's 64 bytes, though the ESP32-S3 only does classic CAN, so
//! one type serves the chips that have FD (ESP32-C5, ESP32-S31).

use std::fmt;

/// The most data a frame carries: CAN FD's 64 bytes.
pub const MAX_DATA_LEN: usize = 64;
/// An FD frame's flags: bit rate switch, and error state indicator.
pub const FD_BRS: u8 = 1;
pub const FD_ESI: u8 = 2;

/// The largest standard and extended identifiers.
const STANDARD_MAX: u32 = 0x7FF;
const EXTENDED_MAX: u32 = 0x1FFF_FFFF;

/// The largest classic DLC: 9 to 15 mean 8 bytes (ISO 11898-1).
const CLASSIC_DLC_MAX: u8 = 15;

/// What a frame is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A classic data frame, of 8 bytes at most.
    Data,
    /// A remote frame, asking for data of its length.
    Remote,
    /// An FD frame.
    Fd,
}

/// A CAN frame.
///
/// A classic frame keeps its DLC (0 to 15) as well as its data: ISO 11898-1 has DLCs 9 to 15 mean
/// 8 bytes, and a protocol above CAN may give the code itself a meaning, so a frame of 8 bytes
/// with a DLC of 12 is a different frame from one with a DLC of 8.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    id: u32,
    extended: bool,
    kind: Kind,
    fd_flags: u8,
    /// The length of its data, or for a remote frame, of the data it asks for (8 at most).
    len: u8,
    /// A classic frame's DLC; an FD frame's follows from its length.
    dlc: u8,
    data: [u8; MAX_DATA_LEN],
}

impl Frame {
    /// A classic data frame, with a DLC of its length: `None` if `id` doesn't fit, or `data` is
    /// over 8 bytes.
    #[must_use]
    pub fn new(id: u32, extended: bool, data: &[u8]) -> Option<Self> {
        Self::new_with_dlc(id, extended, data, u8::try_from(data.len()).ok()?)
    }

    /// A classic data frame with DLC `dlc`, which may be 9 to 15 for 8 bytes: `None` if `id`
    /// doesn't fit, `dlc` is over 15, or `data` isn't the length it stands for (`dlc` bytes up to
    /// 8, and 8 for 9 to 15).
    #[must_use]
    pub fn new_with_dlc(id: u32, extended: bool, data: &[u8], dlc: u8) -> Option<Self> {
        if dlc > CLASSIC_DLC_MAX || data.len() != usize::from(dlc.min(8)) {
            return None;
        }
        let mut frame = Self::of(id, extended, Kind::Data, 0, data)?;
        frame.dlc = dlc;
        Some(frame)
    }

    /// A remote frame with DLC `dlc`, asking for `dlc` bytes, or 8 for a DLC of 9 to 15: `None`
    /// if `id` doesn't fit, or `dlc` is over 15.
    #[must_use]
    pub fn new_remote(id: u32, extended: bool, dlc: u8) -> Option<Self> {
        if dlc > CLASSIC_DLC_MAX {
            return None;
        }
        let mut frame = Self::of(id, extended, Kind::Remote, 0, &[])?;
        (frame.len, frame.dlc) = (dlc.min(8), dlc);
        Some(frame)
    }

    /// An FD frame with `fd_flags` ([`FD_BRS`], [`FD_ESI`]): `None` if `id` doesn't fit, or
    /// `data` isn't of a length an FD frame has (0 to 8, 12, 16, 20, 24, 32, 48 or 64).
    #[must_use]
    pub fn new_fd(id: u32, extended: bool, fd_flags: u8, data: &[u8]) -> Option<Self> {
        fd_len_to_dlc(data.len())?;
        Self::of(id, extended, Kind::Fd, fd_flags & (FD_BRS | FD_ESI), data)
    }

    fn of(id: u32, extended: bool, kind: Kind, fd_flags: u8, data: &[u8]) -> Option<Self> {
        if id > if extended { EXTENDED_MAX } else { STANDARD_MAX } {
            return None;
        }
        let mut frame = Frame {
            id,
            extended,
            kind,
            fd_flags,
            len: 0,
            dlc: 0,
            data: [0; MAX_DATA_LEN],
        };
        frame.data[..data.len()].copy_from_slice(data);
        frame.len = u8::try_from(data.len()).ok()?;
        frame.dlc = frame.len;
        Some(frame)
    }

    /// Its identifier, 11 or 29 bits.
    #[must_use]
    pub fn id(&self) -> u32 {
        self.id
    }

    /// Whether its identifier is extended (29 bits).
    #[must_use]
    pub fn is_extended(&self) -> bool {
        self.extended
    }

    #[must_use]
    pub fn kind(&self) -> Kind {
        self.kind
    }

    /// An FD frame's flags.
    #[must_use]
    pub fn fd_flags(&self) -> u8 {
        self.fd_flags
    }

    /// Its length: of its data, or for a remote frame, of the data it asks for; 8 at most for a
    /// classic frame, whatever its DLC.
    #[must_use]
    pub fn len(&self) -> usize {
        self.len.into()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Its data; none for a remote frame.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        match self.kind {
            Kind::Remote => &[],
            Kind::Data | Kind::Fd => &self.data[..self.len()],
        }
    }

    /// Its data length code (0 to 15): a classic frame's as it was made or heard, which can be 9
    /// to 15 for 8 bytes; an FD frame's for its length.
    #[must_use]
    pub fn dlc(&self) -> u8 {
        match self.kind {
            Kind::Fd => fd_len_to_dlc(self.len()).unwrap_or(15),
            Kind::Data | Kind::Remote => self.dlc,
        }
    }
}

impl fmt::Debug for Frame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let id = if self.extended { format!("{:08X}", self.id) } else { format!("{:03X}", self.id) };
        write!(f, "{id} {:?} [{}]", self.kind, self.len)?;
        for byte in self.data() {
            write!(f, " {byte:02X}")?;
        }
        if self.kind != Kind::Fd && self.dlc > 8 {
            write!(f, " DLC {}", self.dlc)?;
        }
        Ok(())
    }
}

/// The length an FD frame's data length code stands for.
pub(crate) fn fd_dlc_to_len(dlc: u8) -> usize {
    match dlc {
        0..=8 => dlc.into(),
        9 => 12,
        10 => 16,
        11 => 20,
        12 => 24,
        13 => 32,
        14 => 48,
        _ => 64,
    }
}

/// The data length code of an FD frame of `len` bytes, if it is a length an FD frame has.
fn fd_len_to_dlc(len: usize) -> Option<u8> {
    Some(match len {
        0..=8 => u8::try_from(len).ok()?,
        12 => 9,
        16 => 10,
        20 => 11,
        24 => 12,
        32 => 13,
        48 => 14,
        64 => 15,
        _ => return None,
    })
}

/// A can-hal identifier as this crate's: the number, and whether it is extended.
fn from_hal_id(id: can_hal::CanId) -> (u32, bool) {
    match id {
        can_hal::CanId::Standard(id) => (u32::from(id), false),
        can_hal::CanId::Extended(id) => (id, true),
    }
}

/// A frame's identifier as can-hal's.
fn hal_id(frame: &Frame) -> Option<can_hal::CanId> {
    if frame.extended {
        can_hal::CanId::new_extended(frame.id)
    } else {
        u16::try_from(frame.id).ok().and_then(can_hal::CanId::new_standard)
    }
}

impl From<&can_hal::CanFrame> for Frame {
    /// A classic data or remote frame, with its DLC.
    ///
    /// # Panics
    ///
    /// Never: a `CanFrame`'s identifier, data and DLC are within a classic frame's.
    fn from(frame: &can_hal::CanFrame) -> Self {
        let (id, extended) = from_hal_id(frame.id());
        let dlc = u8::try_from(frame.dlc()).expect("a classic DLC, 15 at most");
        if frame.is_remote_frame() {
            Self::new_remote(id, extended, dlc)
        } else {
            Self::new_with_dlc(id, extended, frame.data(), dlc)
        }
        .expect("a CanFrame fits a classic frame")
    }
}

impl TryFrom<&Frame> for can_hal::CanFrame {
    type Error = ();

    /// A classic data or remote frame, with its DLC; an FD frame is none.
    fn try_from(frame: &Frame) -> Result<Self, ()> {
        let id = hal_id(frame).ok_or(())?;
        let dlc = usize::from(frame.dlc);
        match frame.kind {
            Kind::Data => can_hal::CanFrame::new_with_dlc(id, frame.data(), dlc),
            Kind::Remote => can_hal::CanFrame::new_remote(id, dlc),
            Kind::Fd => None,
        }
        .ok_or(())
    }
}

impl From<&can_hal::Frame> for Frame {
    /// A classic frame as from a `CanFrame`, or an FD frame with its flags (bit rate switch, error
    /// state indicator).
    ///
    /// # Panics
    ///
    /// Never: a can-hal FD frame's identifier and length are within an FD frame's.
    fn from(frame: &can_hal::Frame) -> Self {
        match frame {
            can_hal::Frame::Can(frame) => Frame::from(frame),
            can_hal::Frame::Fd(frame) => {
                let (id, extended) = from_hal_id(frame.id());
                let flags = if frame.brs() { FD_BRS } else { 0 } | if frame.esi() { FD_ESI } else { 0 };
                Frame::new_fd(id, extended, flags, frame.data()).expect("a CanFdFrame fits an FD frame")
            }
        }
    }
}

impl TryFrom<&Frame> for can_hal::Frame {
    type Error = ();

    /// A classic data or remote frame, or an FD frame with its flags; never fails for a frame
    /// the controller heard.
    fn try_from(frame: &Frame) -> Result<Self, ()> {
        match frame.kind {
            Kind::Data | Kind::Remote => can_hal::CanFrame::try_from(frame).map(can_hal::Frame::Can),
            Kind::Fd => {
                let id = hal_id(frame).ok_or(())?;
                let (brs, esi) = (frame.fd_flags & FD_BRS != 0, frame.fd_flags & FD_ESI != 0);
                can_hal::CanFdFrame::new(id, frame.data(), brs, esi).map(can_hal::Frame::Fd).ok_or(())
            }
        }
    }
}
