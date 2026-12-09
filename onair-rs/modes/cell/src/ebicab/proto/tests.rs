// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The SUBSET-026 header and packet layouts are read from the openETCS XML transcription of chapter 7 (THIRD_PARTY.md).

use super::*;

#[test]
fn encode_decode_round_trip() {
    for lng in [true, false] {
        let h = Header {
            q_updown: 1,
            m_version: 33,
            n_pig: 1,
            n_total: 2,
            m_mcount: 255,
            nid_c: 466,
            nid_bg: 1201,
            q_link: 1,
            first_packet: 255,
            ..Header::default()
        };
        let u = user_bits_from_header(&h, if lng { 830 } else { 210 });
        let t = (1..4096)
            .map(|b| encode(&u, lng, b))
            .find(|t| !t.is_empty())
            .unwrap();
        let n = t.len();
        // a window starting 100 bits in, n + r bits long, also inverted
        for inv in [0u8, 1] {
            let w: Vec<u8> = (0..n + if lng { 77 } else { 121 })
                .map(|i| t[(i + 100) % n] ^ inv)
                .collect();
            let d = decode_window(&w, lng).expect("decodes");
            assert_eq!(d.user_bits, u);
            assert_eq!(d.inverted, inv == 1);
            assert_eq!(
                (d.header.nid_c, d.header.nid_bg, d.header.n_pig),
                (466, 1201, 1)
            );
        }
        let mut s = Stream::new();
        let mut got = 0;
        for i in 0..3 * n {
            if s.bit(t[(i + 5) % n]) {
                got += 1;
            }
        }
        assert!(got >= 1);
        assert_eq!(s.last.user_bits, u);
    }
}
