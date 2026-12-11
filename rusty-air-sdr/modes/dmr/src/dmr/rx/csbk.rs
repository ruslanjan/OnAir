// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the octets of a standard CSBK (FID 0) are: two addresses or not, and the channel of a grant
//! (ETSI TS 102 361-2 and TS 102 361-4).
//!
//! Only some CSBKs carry the target address in octets 2..4 and the source address in octets 5..7. An aloha
//! (C_ALOHA), an announcement or a channel timing CSBK carries the system code, a mask, a channel and so on there:
//! read as addresses they made a call "0 -> 12845057" that the Calls tab showed for as long as the control channel
//! was heard. A grant gives the call's channel: logical physical channel number (12 bits), logical slot (1 bit),
//! late entry, emergency and offset (1 bit each), then the two addresses.

/// The voice or data channel a grant gives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Grant {
    /// Logical physical channel number: the network's own channel number (its channel plan gives the frequency).
    pub lpcn: u16,
    /// The time slot on that channel, 1 or 2.
    pub slot: u8,
    pub late_entry: bool,
    pub emergency: bool,
    /// A voice grant (the others give a data channel).
    pub voice: bool,
    /// The target is a talkgroup.
    pub group: bool,
}

/// True when octets 2..4 of the CSBK are the target address and octets 5..7 the source address.
pub(super) fn has_addresses(opcode: i32) -> bool {
    matches!(
        opcode,
        // unit to unit voice request and answer, ahoy, ackvitation, random access, acknowledgements, UDT headers,
        // negative acknowledgement, maintenance, clear, protect, grants, BS activation, preamble
        0x04 | 0x05 | 0x1A..=0x1C | 0x1E..=0x26 | 0x2A | 0x2E | 0x2F | 0x30..=0x38 | 0x3D
    )
}

/// The channel of a grant (opcodes 0x30 to 0x37).
pub(super) fn grant(opcode: i32, data: &[u8; 8]) -> Option<Grant> {
    if !(0x30..=0x37).contains(&opcode) {
        return None;
    }
    let w = u16::from_be_bytes([data[0], data[1]]);
    Some(Grant {
        lpcn: w >> 4,
        slot: if w & 0x8 != 0 { 2 } else { 1 },
        late_entry: w & 0x4 != 0,
        emergency: w & 0x2 != 0,
        // private, talkgroup, broadcast talkgroup and duplex private voice
        voice: matches!(opcode, 0x30 | 0x31 | 0x32 | 0x35),
        group: matches!(opcode, 0x31 | 0x32 | 0x34),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_grant_gives_its_channel_and_slot() {
        // talkgroup voice channel grant: channel 0x123 = 291, slot 1, late entry, target 100, source 200
        let g = grant(0x31, &[0x12, 0x34, 0, 0, 100, 0, 0, 200]).unwrap();
        assert_eq!(
            (g.lpcn, g.slot, g.late_entry, g.emergency, g.voice, g.group),
            (291, 1, true, false, true, true)
        );
        let g = grant(0x31, &[0x04, 0x5A, 0, 0, 1, 0, 0, 2]).unwrap();
        assert_eq!(
            (g.lpcn, g.slot, g.late_entry, g.emergency),
            (69, 2, false, true)
        );
        assert!(!grant(0x30, &[0; 8]).unwrap().group);
        assert!(!grant(0x34, &[0; 8]).unwrap().voice);
        assert!(grant(0x19, &[0; 8]).is_none());
    }

    #[test]
    fn an_aloha_has_no_addresses() {
        assert!(!has_addresses(0x19) && !has_addresses(0x28) && !has_addresses(0x07));
        assert!(has_addresses(0x31) && has_addresses(0x04));
    }
}
