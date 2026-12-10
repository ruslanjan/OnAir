// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The pure rules of the swarm with hostile input (after `tests/net/test_swarm.cpp`).

use super::*;

const NOW: i64 = 1_800_000_000_000;

fn ann(id: &str, name: &str) -> Announce {
    Announce {
        id: id.into(),
        name: name.into(),
        radio: "RTL-SDR".into(),
        mode: "ADS-B".into(),
        summary: "42 aircraft".into(),
        lo_hz: 24e6,
        hi_hz: 1766e6,
        load: 12,
        ctl_port: 47832,
    }
}

fn ip(a: u32, b: u32, c: u32, d: u32) -> u32 {
    (a << 24) | (b << 16) | (c << 8) | d
}

/// A fixed sequence of "random" bytes, so a test can repeat an exchange.
fn counter_rand(start: u8) -> RandFn {
    let mut n = start;
    Box::new(move |p: &mut [u8]| {
        for b in p {
            *b = n;
            n = n.wrapping_mul(31).wrapping_add(7);
        }
    })
}

#[test]
fn announce_round_trip_and_strict_parse() {
    let a = ann("0123456789abcdef", "Shack Pi");
    let pkt = encode_announce(&a);
    assert!(pkt.starts_with("OASWARM1\nid=0123456789abcdef\nname=Shack Pi\n"));
    assert!(pkt.contains("lo=24000000\nhi=1766000000\nload=12\nport=47832\n"));
    assert_eq!(parse_announce(pkt.as_bytes()), Ok(a.clone()));

    // Control characters and '=' in a name do not break the packet.
    let mut odd = a.clone();
    odd.name = "a=b\nid=ffffffffffffffff".into();
    let back = parse_announce(encode_announce(&odd).as_bytes()).unwrap();
    assert_eq!(back.id, a.id);
    assert_eq!(back.name, "a b id ffffffffffffffff");

    let bad = |s: &str| parse_announce(s.as_bytes()).unwrap_err();
    assert_eq!(
        bad("OASWARM2\nid=0123456789abcdef\nname=x\nlo=1\nhi=2\n"),
        "magic"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\nlo=1\nhi=2"),
        "no final newline"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789ABCDEF\nname=x\nlo=1\nhi=2\n"),
        "id"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\nname=y\nlo=1\nhi=2\n"),
        "duplicate key"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\nlo=1\nhi=2\nevil=1\n"),
        "unknown key"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\nlo=5\nhi=2\n"),
        "range"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\nlo=1\n"),
        "missing field"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\nlo=1\nhi=2\nload=101\n"),
        "load"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\nlo=1\nhi=2\nport=70000\n"),
        "port"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\nlo=nan\nhi=2\n"),
        "lo"
    );
    assert_eq!(
        bad("OASWARM1\nid=0123456789abcdef\nname=x\n\nlo=1\nhi=2\n"),
        "bad line"
    );
    assert_eq!(
        bad(&format!(
            "OASWARM1\nid=0123456789abcdef\nname={}\nlo=1\nhi=2\n",
            "n".repeat(33)
        )),
        "name"
    );
    assert_eq!(
        parse_announce(b"OASWARM1\nid=0123456789abcdef\nname=x\0y\nlo=1\nhi=2\n"),
        Err("NUL byte")
    );
    assert_eq!(parse_announce(&vec![b'a'; 513]), Err("size"));
    assert!(announce_preview(&a).contains("Tunable range: 24.000 - 1766.000 MHz"));
}

#[test]
fn parse_announce_survives_mutations() {
    let base = encode_announce(&ann("0123456789abcdef", "Shack Pi")).into_bytes();
    let mut seed = 12345u32;
    for _ in 0..20_000 {
        let mut p = base.clone();
        for _ in 0..3 {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let at = (seed >> 8) as usize % p.len();
            match seed & 3 {
                0 => p[at] = (seed >> 16) as u8,
                1 => {
                    p.remove(at);
                }
                2 => p.insert(at, (seed >> 16) as u8),
                _ => p.truncate(at.max(1)),
            }
        }
        if let Ok(a) = parse_announce(&p) {
            assert!(
                a.id.len() == 16
                    && !a.name.is_empty()
                    && a.hi_hz >= a.lo_hz
                    && (0..=100).contains(&a.load)
            );
        }
    }
}

#[test]
fn private_addresses_and_subnets() {
    for (a, ok) in [
        (ip(10, 1, 2, 3), true),
        (ip(172, 16, 0, 1), true),
        (ip(172, 32, 0, 1), false),
        (ip(192, 168, 1, 9), true),
        (ip(169, 254, 3, 3), true),
        (ip(8, 8, 8, 8), false),
        (ip(127, 0, 0, 1), true),
    ] {
        assert_eq!(is_private_ipv4(a), ok, "{a:#x}");
    }
    let mask24 = 0xFFFF_FF00;
    assert!(on_local_subnet(
        ip(192, 168, 1, 7),
        ip(192, 168, 1, 2),
        mask24
    ));
    assert!(!on_local_subnet(
        ip(192, 168, 2, 7),
        ip(192, 168, 1, 2),
        mask24
    ));
    assert!(
        !on_local_subnet(ip(192, 168, 1, 7), ip(192, 168, 1, 2), 0xFF00_FF00),
        "a mask with a hole"
    );
    assert!(
        !on_local_subnet(ip(192, 168, 1, 7), ip(192, 168, 1, 2), 0xF000_0000),
        "wider than /8"
    );
    assert!(
        !on_local_subnet(ip(239, 255, 77, 31), ip(239, 255, 77, 1), mask24),
        "multicast source"
    );
}

#[test]
fn node_table_rules() {
    let (local, mask) = (ip(192, 168, 1, 2), 0xFFFF_FF00);
    let mut t = NodeTable::new("aaaaaaaaaaaaaaaa");
    let a = ann("0123456789abcdef", "B node");
    assert_eq!(
        t.update(
            &ann("aaaaaaaaaaaaaaaa", "me"),
            ip(192, 168, 1, 3),
            local,
            mask,
            0
        ),
        TableResult::SelfId
    );
    assert_eq!(
        t.update(&a, ip(8, 8, 8, 8), local, mask, 0),
        TableResult::BadSource
    );
    assert_eq!(
        t.update(&a, ip(10, 0, 0, 5), local, mask, 0),
        TableResult::WrongSubnet
    );
    assert_eq!(
        t.update(&a, ip(192, 168, 1, 3), local, mask, 0),
        TableResult::Accepted
    );
    assert_eq!(
        t.update(&a, ip(192, 168, 1, 3), local, mask, 500),
        TableResult::RateLimited
    );
    assert_eq!(
        t.update(&a, ip(192, 168, 1, 3), local, mask, 1500),
        TableResult::Accepted
    );
    // Another address cannot take a live id; after the expiry time it can.
    assert_eq!(
        t.update(&a, ip(192, 168, 1, 4), local, mask, 2000),
        TableResult::Spoofed
    );
    assert_eq!(
        t.update(&a, ip(192, 168, 1, 4), local, mask, 40_000),
        TableResult::Accepted
    );
    // At most four ids from one address.
    let mut t = NodeTable::new("");
    for k in 0..6 {
        let r = t.update(
            &ann(&format!("{k:016x}"), "n"),
            ip(192, 168, 1, 9),
            local,
            mask,
            k * 2000,
        );
        assert_eq!(
            r,
            if k < 4 {
                TableResult::Accepted
            } else {
                TableResult::TableFull
            }
        );
    }
    // The table holds `max` nodes, sorted by name then id, and entries expire.
    let mut t = NodeTable::with_limits("", 30_000, 3);
    for k in 0..5u32 {
        let r = t.update(
            &ann(
                &format!("{k:016x}"),
                ["zed", "amy", "bob", "x", "y"][k as usize],
            ),
            ip(192, 168, 1, 10 + k),
            local,
            mask,
            0,
        );
        assert_eq!(
            r,
            if k < 3 {
                TableResult::Accepted
            } else {
                TableResult::TableFull
            }
        );
    }
    assert_eq!(
        t.list()
            .iter()
            .map(|n| n.info.name.as_str())
            .collect::<Vec<_>>(),
        ["amy", "bob", "zed"]
    );
    t.expire(30_001);
    assert!(t.is_empty());
}

#[test]
fn merger_joins_the_same_message() {
    let mut m = MessageMerger::new(2000, 3);
    let msg = |kind: &str, text: &str, node: &str, t: i64| Msg {
        kind: kind.into(),
        text: text.into(),
        node_id: node.into(),
        time_ms: t,
    };
    assert_eq!(
        m.add(&msg("aprs", "N0CALL>APRS: Hello  World", "n1", NOW), NOW),
        MergeResult::New
    );
    assert_eq!(
        m.add(
            &msg("aprs", "n0call>aprs: hello world ", "n2", NOW + 900),
            NOW
        ),
        MergeResult::Duplicate
    );
    assert_eq!(
        m.add(
            &msg("aprs", "n0call>aprs: hello world", "n2", NOW + 950),
            NOW
        ),
        MergeResult::Duplicate
    );
    assert_eq!(m.rows()[0].nodes, ["n1", "n2"]);
    assert_eq!(
        m.add(
            &msg("aprs", "N0CALL>APRS: Hello World", "n1", NOW + 5000),
            NOW
        ),
        MergeResult::New,
        "outside the window"
    );
    assert_eq!(
        m.add(&msg("ais", "N0CALL>APRS: Hello World", "n1", NOW), NOW),
        MergeResult::New,
        "another kind"
    );
    for (bad, why) in [
        (msg("APRS", "x", "n1", NOW), "kind"),
        (msg("aprs", "", "n1", NOW), "empty"),
        (msg("aprs", "   ", "n1", NOW), "only spaces"),
        (msg("aprs", &"x".repeat(513), "n1", NOW), "too long"),
        (msg("aprs", "x", "", NOW), "no node"),
        (msg("aprs", "x", "n1", NOW - 2 * 86_400_000), "old clock"),
        (msg("aprs", "x\0y", "n1", NOW), "NUL"),
    ] {
        assert_eq!(m.add(&bad, NOW), MergeResult::Rejected, "{why}");
    }
    // Only the newest rows are kept and an old row is not matched again.
    for k in 0..10 {
        m.add(&msg("pager", &format!("page {k}"), "n1", NOW), NOW);
    }
    assert_eq!(m.rows().len(), 3);
    assert_eq!(
        m.add(&msg("pager", "page 0", "n3", NOW), NOW),
        MergeResult::New
    );
    assert_eq!(MessageMerger::normalise("  A\t b\r\nC "), "a b c");
}

#[test]
fn track_board_keeps_the_newest_position() {
    let mut b = TrackBoard::new(2, 120_000);
    assert!(b.update("adsb", "4840D6", 52.1, 4.9, "n1", NOW, NOW));
    assert!(b.update("adsb", "4840D6", 52.2, 5.0, "n2", NOW + 1000, NOW));
    assert!(
        b.update("adsb", "4840D6", 50.0, 3.0, "n1", NOW - 1000, NOW),
        "an older report adds only the tag"
    );
    let t = &b.list()[0];
    assert_eq!(
        (t.lat, t.lon, t.node_id.as_str(), t.nodes.len()),
        (52.2, 5.0, "n2", 2)
    );
    assert!(!b.update("adsb", "48 40", 52.0, 4.0, "n1", NOW, NOW));
    assert!(!b.update("adsb", "A1", 0.0, 0.0, "n1", NOW, NOW));
    assert!(!b.update("adsb", "A1", 91.0, 4.0, "n1", NOW, NOW));
    assert!(!b.update("adsb", "A1", f64::NAN, 4.0, "n1", NOW, NOW));
    assert!(b.update("ais", "244123456", 51.9, 4.1, "n1", NOW, NOW));
    assert!(
        !b.update("ais", "244000000", 51.9, 4.1, "n1", NOW, NOW),
        "the board is full"
    );
    b.expire(NOW + 121_001);
    assert!(b.is_empty());
}

#[test]
fn split_range_shares_the_work() {
    let cap = |id: &str, lo: f64, hi: f64, bw: f64, load: i32| Cap {
        id: id.into(),
        min_hz: lo,
        max_hz: hi,
        bw_hz: bw,
        load,
    };
    // Two equal nodes: each gets half, and the slices cover the range with no gap and no overlap.
    let r = split_range(
        88e6,
        108e6,
        &[
            cap("a", 24e6, 1700e6, 2e6, 0),
            cap("b", 24e6, 1700e6, 2e6, 0),
        ],
        100e3,
    )
    .unwrap();
    let total = |id: &str| {
        r.slices
            .iter()
            .filter(|s| s.id == id)
            .map(|s| s.hi_hz - s.lo_hz)
            .sum::<f64>()
    };
    assert_eq!((total("a"), total("b")), (10e6, 10e6));
    assert!(r.uncovered.is_empty());
    assert_eq!(r.slices.first().unwrap().lo_hz, 88e6);
    assert_eq!(r.slices.last().unwrap().hi_hz, 108e6);
    assert!(r.slices.windows(2).all(|w| w[0].hi_hz == w[1].lo_hz));
    // A wider and idle node gets more than a narrow and loaded node.
    let r = split_range(
        100e6,
        160e6,
        &[
            cap("wide", 1e6, 6e9, 20e6, 0),
            cap("narrow", 24e6, 1700e6, 2e6, 80),
        ],
        25e3,
    )
    .unwrap();
    let total = |id: &str| {
        r.slices
            .iter()
            .filter(|s| s.id == id)
            .map(|s| s.hi_hz - s.lo_hz)
            .sum::<f64>()
    };
    assert!(total("wide") > 5.0 * total("narrow") && total("narrow") > 0.0);
    // A part that nobody can tune is reported, and adjacent slices of one node are one slice.
    let r = split_range(10e6, 40e6, &[cap("a", 24e6, 30e6, 2e6, 0)], 100e3).unwrap();
    assert_eq!(r.uncovered, [(10e6, 24e6), (30e6, 40e6)]);
    assert_eq!(
        r.slices,
        [Slice {
            id: "a".into(),
            lo_hz: 24e6,
            hi_hz: 30e6
        }]
    );
    for (lo, hi, caps, step) in [
        (5.0, 1.0, vec![cap("a", 0.0, 1e9, 1e6, 0)], 1e3),
        (1.0, 5.0, vec![], 1e3),
        (1.0, 5.0, vec![cap("a", 0.0, 1e9, 1e6, 0)], 0.0),
        (
            1.0,
            5.0,
            vec![cap("a", 0.0, 1e9, 1e6, 0), cap("a", 0.0, 1e9, 1e6, 0)],
            1.0,
        ),
        (1.0, 5.0, vec![cap("a", 0.0, 1e9, -1.0, 0)], 1.0),
        (1.0, 5.0, vec![cap("a", 0.0, 1e9, 1e6, 101)], 1.0),
        (f64::NAN, 5.0, vec![cap("a", 0.0, 1e9, 1e6, 0)], 1.0),
    ] {
        assert!(split_range(lo, hi, &caps, step).is_err());
    }
    assert_eq!(
        split_range(0.0, 1e12, &[cap("a", 0.0, 1e12, 1.0, 0)], 1.0),
        Err("range needs too many slices")
    );
}

#[test]
fn merge_hits_keeps_the_strongest() {
    let hit = |f: f64, level: f64, n: &str| Hit {
        freq_hz: f,
        level,
        node_id: n.into(),
    };
    let m = merge_hits(
        &[
            hit(100.2e6, -40.0, "a"),
            hit(100.201e6, -30.0, "b"),
            hit(145.5e6, -60.0, "a"),
            hit(f64::NAN, 0.0, "a"),
            hit(-5.0, 0.0, "a"),
            hit(1e6, 0.0, ""),
        ],
        5e3,
    );
    assert_eq!(m.len(), 2);
    assert_eq!(
        (m[0].freq_hz, m[0].level, m[0].nodes.len()),
        (100.201e6, -30.0, 2)
    );
    assert_eq!(m[1].nodes, ["a"]);
    assert_eq!(
        merge_hits(&[hit(1e6, 1.0, "a"), hit(1e6 + 1.0, 2.0, "b")], f64::NAN).len(),
        2
    );
}

#[test]
fn pairing_code_text() {
    let code = new_pairing_code(&mut counter_rand(1));
    assert_eq!(code.len(), 32);
    assert!(
        code.bytes()
            .all(|c| c.is_ascii_uppercase() || (b'2'..=b'7').contains(&c))
    );
    let typed = format!(
        "{} {}-{}",
        code[..4].to_lowercase(),
        &code[4..20],
        &code[20..]
    );
    assert_eq!(normalise_pairing_code(&typed), code);
    assert_eq!(normalise_pairing_code(&code[..31]), "");
    assert_eq!(normalise_pairing_code(&format!("{code}A")), "");
    assert_eq!(normalise_pairing_code(&code.replace(&code[..1], "1")), "");
    assert_ne!(
        new_pairing_code(&mut system_random()),
        new_pairing_code(&mut system_random())
    );
}

/// Run the whole handshake; the result is (token of the initiator, token of the responder).
fn pair(code_shown: &str, code_typed: &str) -> (Option<String>, Option<String>) {
    let mut r = PairResponder::new(counter_rand(9));
    let mut i = PairInitiator::new(counter_rand(77));
    assert!(r.offer(code_shown, 0, 120_000));
    let chal = r.handle(&i.hello(), "peer", 10);
    let proof = i.handle(&chal, code_typed);
    let ok = r.handle(&proof, "peer", 20);
    i.handle(&ok, code_typed);
    (
        i.paired().then(|| i.token().to_string()),
        r.take_paired().map(|t| t.0),
    )
}

#[test]
fn pairing_gives_both_sides_the_token() {
    let code = new_pairing_code(&mut counter_rand(3));
    let (a, b) = pair(&code, &code);
    assert!(a.is_some() && a == b);
    assert_eq!(a.unwrap().len(), 24);
    let other = new_pairing_code(&mut counter_rand(4));
    assert_eq!(pair(&code, &other), (None, None));
}

#[test]
fn pairing_rules() {
    let code = new_pairing_code(&mut counter_rand(3));
    let mut r = PairResponder::new(counter_rand(9));
    assert!(
        !r.offer("", 0, 1000)
            && !r.offer("short", 0, 1000)
            && !r.offer(&code.to_lowercase(), 0, 1000)
    );
    assert_eq!(
        r.handle("OAPAIR1 HELLO 00112233445566778899aabbccddeeff", "p", 0),
        "OAPAIR1 ERR not pairing"
    );
    assert!(r.offer(&code, 0, 120_000));
    assert_eq!(r.handle("OAPAIR1 HELLO zz", "p", 1), "OAPAIR1 ERR syntax");
    assert_eq!(
        r.handle("OAPAIR1  HELLO 00112233445566778899aabbccddeeff", "p", 1),
        "OAPAIR1 ERR syntax"
    );
    assert_eq!(
        r.handle(&format!("OAPAIR1 PROOF {}", "0".repeat(64)), "p", 1),
        "OAPAIR1 ERR no challenge"
    );
    assert!(
        r.handle("OAPAIR1 HELLO 00112233445566778899aabbccddeeff", "p", 2)
            .starts_with("OAPAIR1 CHAL ")
    );
    // A second peer is refused while one is in the handshake.
    assert_eq!(
        r.handle("OAPAIR1 HELLO 00112233445566778899aabbccddeeff", "q", 3),
        "OAPAIR1 ERR busy"
    );
    // Three wrong proofs lock the offer.
    for k in 0..3 {
        if k > 0 {
            assert!(
                r.handle("OAPAIR1 HELLO 00112233445566778899aabbccddeeff", "p", 4)
                    .starts_with("OAPAIR1 CHAL ")
            );
        }
        assert_eq!(
            r.handle(&format!("OAPAIR1 PROOF {}", "0".repeat(64)), "p", 5),
            "OAPAIR1 ERR bad proof"
        );
    }
    assert_eq!(r.state(6), PairState::Locked);
    assert_eq!(
        r.handle("OAPAIR1 HELLO 00112233445566778899aabbccddeeff", "p", 7),
        "OAPAIR1 ERR locked"
    );
    // The offer expires, and a good pairing works once.
    assert!(r.offer(&code, 100, 1000));
    assert_eq!(r.state(1100), PairState::Idle);
    assert!(r.offer(&code, 2000, 1000));
    let mut i = PairInitiator::new(counter_rand(5));
    let chal = r.handle(&i.hello(), "p", 2001);
    let ok = r.handle(&i.handle(&chal, &code), "p", 2002);
    assert!(ok.starts_with("OAPAIR1 OK "));
    assert_eq!(r.state(2003), PairState::Done);
    assert_eq!(r.handle(&i.hello(), "p", 2004), "OAPAIR1 ERR not pairing");
    assert!(r.take_paired().is_some() && r.take_paired().is_none());
    // A responder that does not know the code cannot make the initiator accept.
    let mut i = PairInitiator::new(counter_rand(5));
    i.hello();
    assert!(
        i.handle("OAPAIR1 CHAL 00112233445566778899aabbccddeeff", &code)
            .starts_with("OAPAIR1 PROOF ")
    );
    i.handle(
        &format!("OAPAIR1 OK {} {}", "0".repeat(64), "0".repeat(48)),
        &code,
    );
    assert!(i.failed() && !i.paired() && i.token().is_empty());
}

#[test]
fn tokens_and_the_whitelist() {
    let mut b = TokenBook::default();
    b.add("short", "x");
    b.add("0123456789abcdef01234567", "");
    assert!(b.is_empty());
    b.add("0123456789abcdef01234567", "node a");
    b.add("fedcba9876543210fedcba98", "node b");
    b.add("aaaaaaaaaaaaaaaaaaaaaaaa", "node a"); // the same label: replaced
    assert_eq!(b.len(), 2);
    assert_eq!(b.authorise("aaaaaaaaaaaaaaaaaaaaaaaa"), Some("node a"));
    assert_eq!(b.authorise("0123456789abcdef01234567"), None);
    assert_eq!(b.authorise(""), None);
    let id = key_id_of("fedcba9876543210fedcba98");
    assert_eq!(id.len(), 16);
    assert_eq!(
        b.find_by_key_id(&id),
        Some(("fedcba9876543210fedcba98", "node b"))
    );
    assert!(b.revoke("node b") && !b.revoke("node b"));
    assert_eq!(b.find_by_key_id(&id), None);
    for ok in [
        "status",
        "start",
        "stop",
        "set_frequency",
        "set_mode",
        "set_gain",
        "set_rate",
        "scan_slice",
    ] {
        assert!(control_allowed(ok));
    }
    for no in [
        "transmit",
        "ptt",
        "tx_start",
        "keys",
        "voice_keys",
        "settings",
        "tokens",
        "pair",
        "shell",
        "",
        "STATUS",
    ] {
        assert!(!control_allowed(no) && !command_allowed(no), "{no}");
    }
}

#[test]
fn rate_limiter_is_a_token_bucket() {
    let mut r = RateLimiter::new(5.0, 10.0);
    assert_eq!((0..15).filter(|_| r.allow(0)).count(), 10);
    assert!(!r.allow(100));
    assert!(r.allow(300), "0.3 s gives one token at 5 a second");
    assert!(!r.allow(200), "a clock that goes back gives nothing");
    assert_eq!(
        (0..30).filter(|_| r.allow(60_000)).count(),
        10,
        "never more than the burst"
    );
}

#[test]
fn memories_last_write_wins() {
    let mem = |key: &str, name: &str, t: i64, deleted: bool| Mem {
        key: key.into(),
        name: name.into(),
        mode: "fm".into(),
        freq_hz: 145.5e6,
        note: String::new(),
        modified_ms: t,
        deleted,
    };
    let mut local = vec![
        mem("a", "old a", 10, false),
        mem("b", "b", 10, false),
        mem("c", "c", 10, false),
    ];
    let remote = [
        mem("a", "new a", 20, false),
        mem("b", "older b", 5, false),
        mem("c", "c", 30, true),
        mem("d", "d", 1, false),
        mem("bad key!", "x", 1, false),
        mem("e", "x\ny", 1, false),
    ];
    let st = merge_memories(&mut local, &remote);
    assert_eq!(
        st,
        MemMergeStats {
            added: 1,
            updated: 1,
            removed: 1,
            kept: 1,
            rejected: 2
        }
    );
    assert_eq!(
        local.iter().map(|m| m.name.as_str()).collect::<Vec<_>>(),
        ["new a", "b", "c", "d"]
    );
    assert!(local[2].deleted);
    assert!(!mem_valid(&Mem {
        freq_hz: f64::INFINITY,
        ..mem("k", "n", 1, false)
    }));
    assert!(!mem_valid(&Mem {
        modified_ms: -1,
        ..mem("k", "n", 1, false)
    }));
}
