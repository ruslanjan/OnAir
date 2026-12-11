// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice channel grants of the control channel (TIA-102.AABC), as decode fields that the trunking follower reads
//! (`rusty_air_sdr_scan::trunkfollow::grants_from_decode`): `type` "grant", `tg`, `src`, `group`, `channel` ("iden-number"),
//! `freq_hz` (from the identifier table of the site, when it is known), `emergency`, `encrypted`. An update that carries
//! two grants gives the second as `tg2`, `channel_id2`, `freq_hz2`. A grant on a phase 2 (TDMA) channel also says `tdma` "yes" and
//! its `slot` (0 or 1), with the `wacn`, `system` and `nac` of the site that the phase 2 descrambler needs.

use super::*;

/// How long the same grant is not shown again (in samples at 48 kHz). The site repeats the grant of a running call about
/// every second; the follower needs those repeats to retry a call it could not take, the table does not need them all.
pub(super) const GRANT_REPEAT: u64 = 3 * 48_000;

/// One voice grant of a TSBK.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Grant {
    pub ch: i64,
    pub tg: i64,
    /// -1 when the TSBK does not say.
    pub src: i64,
    pub group: bool,
    /// The service options octet (0x80 emergency, 0x40 encrypted); 0 when the TSBK has none.
    pub opts: u64,
}

/// The grants of a TSBK of the standard feature set (MFID 0 or 1): group voice channel grant (0x00), its update (0x02), its
/// explicit update (0x03), unit to unit grant (0x04) and its update (0x06); empty for any other opcode.
pub(super) fn grants(opcode: i32, a: u64) -> Vec<Grant> {
    let g = |ch: u64, tg: u64, src: i64, group: bool, opts: u64| Grant {
        ch: ch as i64,
        tg: tg as i64,
        src,
        group,
        opts,
    };
    match opcode {
        0x00 => vec![g(
            (a >> 40) & 0xFFFF,
            (a >> 24) & 0xFFFF,
            (a & 0xFF_FFFF) as i64,
            true,
            a >> 56,
        )],
        0x02 => vec![
            g((a >> 48) & 0xFFFF, (a >> 32) & 0xFFFF, -1, true, 0),
            g((a >> 16) & 0xFFFF, a & 0xFFFF, -1, true, 0),
        ],
        // options, reserved, transmit channel, receive channel, group: the first channel is the one heard (as OP25)
        0x03 => vec![g((a >> 32) & 0xFFFF, a & 0xFFFF, -1, true, a >> 56)],
        0x04 | 0x06 => vec![g(
            (a >> 48) & 0xFFFF,
            (a >> 24) & 0xFF_FFFF,
            (a & 0xFF_FFFF) as i64,
            false,
            0,
        )],
        _ => Vec::new(),
    }
    .into_iter()
    // a second grant of an update may be empty
    .filter(|g| g.ch != 0 || g.tg != 0)
    .collect()
}

/// The grants of a manufacturer's TSBK: Motorola's patched group grant (0x02) and its update (0x03) have the standard
/// layout of the group grant and its update.
pub(super) fn vendor_grants(mfid: i32, opcode: i32, a: u64) -> Vec<Grant> {
    match (mfid, opcode) {
        (0x90, 0x02) => grants(0x00, a),
        (0x90, 0x03) => grants(0x02, a),
        _ => Vec::new(),
    }
}

impl P25Receiver {
    /// Add the follower's fields of these grants to a decode.
    pub(super) fn grant_fields(&self, mut d: Decode, gs: &[Grant]) -> Decode {
        for (i, g) in gs.iter().take(2).enumerate() {
            let sfx = if i == 0 { "" } else { "2" };
            if i == 0 {
                d = d
                    .field("type", "grant")
                    .field("group", g.group)
                    .field("emergency", if g.opts & 0x80 != 0 { "yes" } else { "no" })
                    .field("encrypted", if g.opts & 0x40 != 0 { "yes" } else { "no" });
                if g.src >= 0 {
                    d = d.field("src", g.src);
                }
                // the keys of the phase 2 descrambler of the site
                if self.site.wacn > 0 {
                    d = d.field("wacn", format!("{:05X}", self.site.wacn));
                }
                if self.site.sys > 0 {
                    d = d.field("system", format!("{:03X}", self.site.sys));
                }
            }
            d = d.field(format!("tg{sfx}"), g.tg).field(
                format!("channel_id{sfx}"),
                format!("{}-{}", (g.ch >> 12) & 15, g.ch & 0xFFF),
            );
            if let Some((f, slot)) = self.freq_of(g.ch).filter(|(f, _)| *f > 0.0) {
                if let Some(slot) = slot {
                    d = d
                        .field(format!("tdma{sfx}"), "yes")
                        .field(format!("slot{sfx}"), slot);
                }
                d = d.field(format!("freq_hz{sfx}"), format!("{f:.0}"));
            }
        }
        d
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn group_grant_fields() {
        // options 0x40 (encrypted), channel 1-0x123, TG 0x2345, source 0x0ABCDE
        let a = (0x40u64 << 56) | (0x1123 << 40) | (0x2345 << 24) | 0x0A_BCDE;
        assert_eq!(
            grants(0x00, a),
            vec![Grant {
                ch: 0x1123,
                tg: 0x2345,
                src: 0x0A_BCDE,
                group: true,
                opts: 0x40
            }]
        );
    }

    #[test]
    fn update_with_two_grants_and_an_empty_one() {
        let a = (0x1001u64 << 48) | (100 << 32) | (0x1002 << 16) | 200;
        let g = grants(0x02, a);
        assert_eq!(
            (g[0].ch, g[0].tg, g[1].ch, g[1].tg),
            (0x1001, 100, 0x1002, 200)
        );
        assert_eq!(grants(0x02, (0x1001u64 << 48) | (100 << 32)).len(), 1);
    }

    #[test]
    fn unit_grant_and_explicit_update() {
        let a = (0x1005u64 << 48) | (0x00_1234 << 24) | 0x00_5678;
        let g = grants(0x04, a)[0];
        assert_eq!(
            (g.ch, g.tg, g.src, g.group),
            (0x1005, 0x1234, 0x5678, false)
        );
        let e = (0x80u64 << 56) | (0x1007 << 32) | (0x1107 << 16) | 77;
        let g = grants(0x03, e)[0];
        assert_eq!((g.ch, g.tg, g.opts), (0x1007, 77, 0x80));
    }

    #[test]
    fn freq_from_the_identifier_table() {
        let mut r = P25Receiver::new();
        r.idens[1] = Some((851_006_250.0, 6_250.0, 1));
        let d = r.grant_fields(
            Decode::new(super::super::super::ID, "x"),
            &grants(0x00, (0x1002u64 << 40) | (5 << 24)),
        );
        let get = |k: &str| {
            d.fields
                .iter()
                .find(|(n, _)| n == k)
                .map(|(_, v)| v.clone())
        };
        assert_eq!(get("freq_hz").as_deref(), Some("851018750"));
        assert_eq!(get("channel_id").as_deref(), Some("1-2"));
        assert_eq!(get("tg").as_deref(), Some("5"));
        assert_eq!(get("type").as_deref(), Some("grant"));
    }

    #[test]
    fn tdma_channel_counts_slots() {
        let mut r = P25Receiver::new();
        r.idens[2] = Some((851_012_500.0, 12_500.0, 2));
        r.site.wacn = 0xBEE00;
        r.site.sys = 0x123;
        // channel 2-7: carrier 3, slot 1
        let d = r.grant_fields(
            Decode::new(super::super::super::ID, "x"),
            &grants(0x00, (0x2007u64 << 40) | (9 << 24)),
        );
        let get = |k: &str| {
            d.fields
                .iter()
                .find(|(n, _)| n == k)
                .map(|(_, v)| v.clone())
        };
        assert_eq!(get("freq_hz").as_deref(), Some("851050000"));
        assert_eq!(get("tdma").as_deref(), Some("yes"));
        assert_eq!(get("slot").as_deref(), Some("1"));
        assert_eq!(get("wacn").as_deref(), Some("BEE00"));
        assert_eq!(get("system").as_deref(), Some("123"));
    }

    #[test]
    fn motorola_patched_group_grants() {
        let a = (0x1123u64 << 40) | (500 << 24) | 4321;
        assert_eq!(vendor_grants(0x90, 0x02, a), grants(0x00, a));
        assert_eq!(vendor_grants(0x90, 0x03, a).len(), 2);
        assert!(vendor_grants(0x90, 0x09, a).is_empty());
    }
}
