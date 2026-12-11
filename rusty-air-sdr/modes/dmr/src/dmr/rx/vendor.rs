// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Link control as a Motorola Capacity Plus network sends it (feature set 0x10), read from recordings of such a
//! network; the layouts are not in the DMR standard.
//!
//! * Voice header, opcode 0x04: service options, then a 16-bit talkgroup in octets 4..5, the rest channel in
//!   octet 6 and a 16-bit source in octets 7..8.
//! * Embedded LC, opcode 0x20, and terminator, opcode 0: the octets of the standard's group call.
//!
//! A network with restricted access also changes the parity of the header and the terminator and the checksum
//! of the embedded LC, so the standard's check fails on a block that arrived without an error. Such an LC is
//! taken when the same nine octets come a second time ([`again`]).

use super::*;

/// The feature set of Motorola.
const FID_MOTOROLA: i32 = 0x10;
/// Capacity Plus: the group call of a voice header.
const FLCO_CAP_PLUS_HEADER: i32 = 0x04;
/// Capacity Plus: the group call of an embedded LC.
const FLCO_CAP_PLUS_EMBEDDED: i32 = 0x20;

/// The LC of a voice call with its addresses where the standard has them, or None when `f` is no call.
pub(super) fn call_lc(f: &FullLc) -> Option<FullLc> {
    let be16 = |i: usize| u32::from(f.raw[i]) << 8 | u32::from(f.raw[i + 1]);
    match (f.fid, f.flco) {
        (FID_MOTOROLA, FLCO_CAP_PLUS_HEADER) => Some(FullLc {
            flco: FLCO_GROUP_VOICE,
            dst: be16(4),
            src: be16(7),
            ..*f
        }),
        (FID_MOTOROLA, FLCO_CAP_PLUS_EMBEDDED) => Some(FullLc {
            flco: FLCO_GROUP_VOICE,
            ..*f
        }),
        (_, FLCO_GROUP_VOICE | FLCO_UNIT_VOICE) => Some(*f),
        _ => None,
    }
}

/// True when `lc` is in `seen`; else it is put there (the last four are kept). Nine zero octets are never taken.
pub(super) fn again(seen: &mut VecDeque<[u8; 9]>, lc: [u8; 9]) -> bool {
    if lc == [0; 9] {
        return false;
    }
    if seen.contains(&lc) {
        return true;
    }
    seen.push_back(lc);
    if seen.len() > 4 {
        seen.pop_front();
    }
    false
}
