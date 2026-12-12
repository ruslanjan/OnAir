// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Plain text for the control channel messages that used to show as a bare hex dump: Motorola's own TSBKs (MFID 0x90),
//! the synchronisation broadcast (network time) and the explicit SNDCP data channel announcement. A hex dump of a good
//! message reads like a decode error; these say what the message is. Layouts as TIA-102.AABC (standard ones) and as
//! SDRTrunk's and OP25's readings of Motorola's (whose layouts are not public: those without a known layout keep their
//! payload in the `raw` field and say so).

/// Motorola's outbound TSBK names (MFID 0x90), by opcode.
pub(super) fn motorola_name(op: i32) -> Option<&'static str> {
    Some(match op {
        0x00 => "MOT_GRG_ADD_CMD",
        0x01 => "MOT_GRG_DEL_CMD",
        0x02 => "MOT_GRG_CN_GRANT",
        0x03 => "MOT_GRG_CN_GRANT_UPDT",
        0x04 => "MOT_EXT_FNCT_CMD",
        0x05 => "MOT_TRAFFIC_CHANNEL",
        0x06 => "MOT_QUE_RSP",
        0x07 => "MOT_DENY_RSP",
        0x08 => "MOT_ACK_RSP",
        0x09 => "MOT_SYS_LOADING",
        0x0A => "MOT_EMERG_ALRM_ACT",
        0x0B => "MOT_CCH_BSI",
        0x0E => "MOT_CCH_PLANNED_SHUTDOWN",
        0x16 => "MOT_TDMA_DATA_CH",
        _ => return None,
    })
}

/// What a Motorola TSBK says, in words, where its layout is known; `None` keeps the generic text.
fn motorola_words(op: i32, a: u64, chan: &dyn Fn(i64) -> String) -> Option<String> {
    match op {
        0x0B => {
            // the base station's CW identifier: eight 6-bit characters (value + 43, 0 = none), then the channel
            let id: String = (0..8).map(|i| ((a >> (58 - 6 * i)) & 0x3F) as u8).filter(|&c| c != 0).map(|c| char::from(c + 43)).collect();
            let ch = (a & 0xFFFF) as i64;
            let id = if id.is_empty() { "no CW identifier".to_string() } else { format!("CW identifier {id}") };
            Some(if ch == 0 { id } else { format!("{id}, control channel {}", chan(ch)) })
        }
        0x00 | 0x01 => {
            // a supergroup and up to three member talkgroups (zero: none)
            let sg = (a >> 48) & 0xFFFF;
            let members: Vec<String> = [(a >> 32) & 0xFFFF, (a >> 16) & 0xFFFF, a & 0xFFFF]
                .iter()
                .filter(|&&g| g != 0 && g != sg)
                .map(|g| g.to_string())
                .collect();
            let verb = if op == 0x00 { "adds" } else { "removes" };
            Some(format!("patch: supergroup {sg} {verb} TG {}", if members.is_empty() { "-".into() } else { members.join(", ") }))
        }
        0x0E => Some("the control channel will shut down".to_string()),
        _ => None,
    }
}

/// The text of a Motorola TSBK that is not a grant: its name, then its meaning or, when the layout is not known, a note
/// that the payload is in the `raw` field.
pub(super) fn motorola_text(op: i32, a: u64, chan: &dyn Fn(i64) -> String) -> String {
    let name = motorola_name(op).map_or_else(|| format!("Motorola opcode 0x{op:02X}"), str::to_string);
    match motorola_words(op, a, chan) {
        Some(w) => format!("{name}: {w}"),
        None => format!("{name} (Motorola status, layout not public)"),
    }
}

/// SYNC_BCST (0x30): the network time that phase 2 slots are counted from.
pub(super) fn sync_text(a: u64) -> String {
    let bits = |hi: u32, len: u32| (a >> (hi + 1 - len)) & ((1 << len) - 1);
    // message bits 16..80 are the argument bits 63..0: bit b of the message is argument bit 79 - b
    let at = |b: u32| 79 - b;
    let field = |first: u32, last: u32| bits(at(first), last - first + 1);
    let (year, month, day) = (2000 + field(40, 46), field(47, 50), field(51, 55));
    let (hour, minute) = (field(56, 60), field(61, 66));
    // micro slots of 7.5 ms since the minute began
    let secs = field(67, 79) as f64 * 0.0075;
    let mut s = format!("network time {year:04}-{month:02}-{day:02} {hour:02}:{minute:02}:{secs:04.1} UTC");
    if field(33, 33) != 0 {
        let h = field(35, 38) as f64 + if field(39, 39) != 0 { 0.5 } else { 0.0 };
        s.push_str(&format!(", local offset {}{h} h", if field(34, 34) != 0 { "-" } else { "+" }));
    }
    if field(29, 29) != 0 {
        s.push_str(", not locked to an outside reference");
    }
    if field(28, 28) != 0 {
        s.push_str(", TDMA not synchronised");
    }
    s
}

/// SNDCP_DATA_CH_ANN_EXP (0x16): the packet data channel of the site (all ones: none).
pub(super) fn sndcp_text(a: u64, chan: &dyn Fn(i64) -> String) -> String {
    let (opts, flags) = ((a >> 56) & 0xFF, (a >> 48) & 0xFF);
    let (down, dac) = ((a >> 32) & 0xFFFF, a & 0xFFFF);
    let access = match (flags & 0x80 != 0, flags & 0x40 != 0) {
        (true, true) => "autonomous and requested access",
        (true, false) => "autonomous access",
        (false, true) => "requested access",
        (false, false) => "no access",
    };
    let ch = if down == 0xFFFF || down == 0 { "no data channel".to_string() } else { format!("data channel {}", chan(down as i64)) };
    format!("{ch}, {access}, access control {dac}, service options 0x{opts:02X}")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chan(c: i64) -> String {
        format!("{}-{}", c >> 12, c & 0xFFF)
    }

    #[test]
    fn base_station_id_says_the_channel() {
        assert_eq!(motorola_text(0x0B, 0x0000_0000_0000_2123, &chan), "MOT_CCH_BSI: no CW identifier, control channel 2-291");
        // "AB1" = 'A'-43, 'B'-43, '1'-43 in the first three characters
        let c = |ch: char| u64::from(ch as u8 - 43);
        let a = (c('A') << 58) | (c('B') << 52) | (c('1') << 46) | 0x1001;
        assert_eq!(motorola_text(0x0B, a, &chan), "MOT_CCH_BSI: CW identifier AB1, control channel 1-1");
    }

    #[test]
    fn unknown_layouts_are_named_not_dumped() {
        let s = motorola_text(0x09, 0x1180_0000_0000_0000, &chan);
        assert_eq!(s, "MOT_SYS_LOADING (Motorola status, layout not public)");
        assert!(!motorola_text(0x05, 0x4000_C000_0000_0800, &chan).contains("4000"));
    }

    #[test]
    fn sync_broadcast_gives_the_time() {
        assert_eq!(sync_text(0x0004_0035_8C01_BB80), "network time 2026-12-12 00:13:52.8 UTC, not locked to an outside reference");
    }

    #[test]
    fn sndcp_without_a_channel() {
        assert_eq!(sndcp_text(0x0040_FFFF_FFFF_0001, &chan), "no data channel, requested access, access control 1, service options 0x00");
    }
}
