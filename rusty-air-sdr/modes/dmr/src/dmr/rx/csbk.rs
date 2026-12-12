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

/// The logical channel number of a grant whose channel is given by absolute parameters in an MBC continuation.
pub(super) const LPCN_ABSOLUTE: u16 = 0xFFF;
/// C_BCAST announcement types (TS 102 361-4 7.2.19): the control channels of the network, and the frequency of a
/// channel of its plan.
pub(super) const ANN_TSCC: u8 = 0;
pub(super) const ANN_CHAN_FREQ: u8 = 5;

/// The absolute parameters of a channel (the continuation block of an MBC).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Absolute {
    /// The logical channel number these frequencies belong to.
    pub lcn: u16,
    /// The base station's transmit frequency (what a receiver tunes to), Hz.
    pub rx_hz: f64,
}

/// The announcement type of a C_BCAST (opcode 0x28).
pub(super) fn announcement(opcode: i32, data: &[u8; 8]) -> Option<u8> {
    (opcode == 0x28).then_some(data[0] >> 3)
}

fn bits(d: &[u8; 10], start: usize, len: usize) -> u32 {
    (start..start + len).fold(0, |a, i| a << 1 | u32::from((d[i / 8] >> (7 - i % 8)) & 1))
}

/// The absolute parameters of an MBC continuation block (the 80 bits before its CRC): CDEF type 0, the channel
/// number in bits 22..34, the uplink frequency in bits 34..57 and the downlink frequency in bits 57..80, each as
/// MHz (10 bits) and 125 Hz steps (13 bits).
pub(super) fn absolute(d: &[u8; 10]) -> Option<Absolute> {
    if bits(d, 16, 4) != 0 {
        return None;
    }
    let lcn = bits(d, 22, 12) as u16;
    let rx_hz = f64::from(bits(d, 57, 10)) * 1e6 + f64::from(bits(d, 67, 13)) * 125.0;
    (lcn != 0 && rx_hz > 0.0).then_some(Absolute { lcn, rx_hz })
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
    fn absolute_parameters_give_the_channel_and_its_frequency() {
        // channel 291, uplink 415.125 MHz, downlink 425.975 MHz
        let mut d = [0u8; 10];
        let mut put = |start: usize, len: usize, v: u32| {
            for i in 0..len {
                let b = (v >> (len - 1 - i)) & 1;
                d[(start + i) / 8] |= (b as u8) << (7 - (start + i) % 8);
            }
        };
        put(0, 1, 1);
        put(22, 12, 291);
        put(34, 10, 415);
        put(44, 13, 1000);
        put(57, 10, 425);
        put(67, 13, 7800);
        let a = absolute(&d).unwrap();
        assert_eq!((a.lcn, a.rx_hz), (291, 425_975_000.0));
        // another CDEF type is not read
        d[2] |= 0x10;
        assert!(absolute(&d).is_none());
        assert_eq!(
            announcement(0x28, &[ANN_CHAN_FREQ << 3, 0, 0, 0, 0, 0, 0, 0]),
            Some(ANN_CHAN_FREQ)
        );
        assert_eq!(announcement(0x31, &[0; 8]), None);
    }

    #[test]
    fn an_aloha_has_no_addresses() {
        assert!(!has_addresses(0x19) && !has_addresses(0x28) && !has_addresses(0x07));
        assert!(has_addresses(0x31) && has_addresses(0x04));
    }
}
