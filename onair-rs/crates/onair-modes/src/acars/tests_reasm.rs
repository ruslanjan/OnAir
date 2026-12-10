// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the multi-block reassembly: the rules (join, repeat, gap, timeout, a new message number) and the receiver with
//! the generator's two-block weather requests.

use super::AcarsReceiver;
use super::rx::reasm::{Fed, Msg, Reassembler, TIMEOUT_S};
use super::signal::GenOptions;
use super::tests::{field, messages, run_rx};

fn blk(num: &str, seq: u8, id: u8, last: bool, text: &str) -> Msg {
    Msg {
        reg: "G-EUPA".into(),
        label: "5Z".into(),
        downlink: true,
        block_id: id,
        msg_num: Some((num.into(), seq)),
        final_block: last,
        text: text.into(),
        ..Msg::default()
    }
}

fn whole(f: Fed) -> (usize, bool, String) {
    match f {
        Fed::Complete(d) => (d.blocks, d.incomplete, d.msg.text),
        Fed::Single(_) => panic!("single"),
        Fed::Held => panic!("held"),
    }
}

#[test]
fn rules() {
    let mut r = Reassembler::default();
    let mut cut = Vec::new();
    // a single block passes as it is
    assert!(matches!(
        r.feed(blk("M01", b'A', b'1', true, "x"), 0.0, &mut cut),
        Fed::Single(_)
    ));
    // three blocks, the second one twice
    assert!(matches!(
        r.feed(blk("M02", b'A', b'2', false, "ab"), 1.0, &mut cut),
        Fed::Held
    ));
    assert!(matches!(
        r.feed(blk("M02", b'B', b'3', false, "cd"), 2.0, &mut cut),
        Fed::Held
    ));
    assert!(matches!(
        r.feed(blk("M02", b'B', b'3', false, "cd"), 2.5, &mut cut),
        Fed::Held
    ));
    assert_eq!(
        whole(r.feed(blk("M02", b'C', b'4', true, "ef"), 3.0, &mut cut)),
        (3, false, "abcdef".into())
    );
    // a missed block: the message is flagged incomplete
    r.feed(blk("M03", b'A', b'5', false, "ab"), 4.0, &mut cut);
    assert_eq!(
        whole(r.feed(blk("M03", b'C', b'7', true, "ef"), 5.0, &mut cut)),
        (2, true, "abef".into())
    );
    // a new message number of the same aircraft and label cuts the old one
    r.feed(blk("M04", b'A', b'8', false, "old"), 6.0, &mut cut);
    assert!(matches!(
        r.feed(blk("M05", b'A', b'9', false, "new"), 7.0, &mut cut),
        Fed::Held
    ));
    assert_eq!(cut.len(), 1);
    assert!(cut[0].incomplete && cut[0].msg.text == "old");
    cut.clear();
    // the last block does not come: the partial message after the timeout
    r.flush(7.0 + TIMEOUT_S + 1.0, &mut cut);
    assert_eq!(cut.len(), 1);
    assert!(cut[0].incomplete && cut[0].msg.text == "new" && cut[0].blocks == 1);
    assert_eq!(r.pending(), 0);
    // an uplink and a downlink of the same aircraft and label are two messages
    let mut up = blk("", 0, b'A', false, "up");
    up.downlink = false;
    up.msg_num = None;
    r.feed(up, 100.0, &mut cut);
    r.feed(blk("M06", b'A', b'1', false, "down"), 100.0, &mut cut);
    assert_eq!(r.pending(), 2);
}

#[test]
fn receiver_joins_the_two_block_messages() {
    let (d, g, _) = run_rx(
        GenOptions::default(),
        10.0,
        20.0,
        4096,
        AcarsReceiver::new(),
    );
    let long: Vec<_> = messages(&g)
        .into_iter()
        .filter(|m| m.2.len() == 2)
        .collect();
    assert!(!long.is_empty(), "the generator sent no two-block message");
    let joined: Vec<_> = d
        .iter()
        .filter(|x| field(x, "blocks") == Some("2"))
        .collect();
    assert_eq!(joined.len(), long.len());
    for (x, m) in joined.iter().zip(&long) {
        assert_eq!(field(x, "text"), Some(m.1.2.as_str()));
        assert_eq!(field(x, "incomplete"), Some("false"));
        assert!(
            x.summary.contains("(2 blocks)") && x.summary.contains("WX REQUEST"),
            "{}",
            x.summary
        );
    }
    // without joining, every block is its own decode
    let mut rx = AcarsReceiver::new();
    rx.join_blocks = false;
    let (d2, g2, _) = run_rx(GenOptions::default(), 10.0, 20.0, 4096, rx);
    assert!(d2.len() >= g2.sent.iter().filter(|(t, _)| *t + 0.7 < 10.0).count());
    assert_eq!(d2.len(), d.len() + long.len());
}
