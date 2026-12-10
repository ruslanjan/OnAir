// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The control channel: frames under tampering and replay, the commands and
//! the whitelist, the three jobs with failing and lying nodes, and the real
//! TCP server and client on loopback (after `tests/net/test_swarm_ctl.cpp`).

use super::host::*;
use super::session::*;
use super::*;
use std::collections::HashMap;
use std::io::{Read, Write};
use std::sync::{Arc, Mutex};

const NOW: i64 = 1_800_000_000_000;
const TOKEN: &str = "0123456789abcdef01234567";

#[derive(Default)]
struct Fake {
    log: Mutex<Vec<String>>,
    msgs: Mutex<Vec<SeqMsg>>,
    mems: Mutex<Vec<Mem>>,
    tracks: Vec<TrackRow>,
    /// What a scan finds.
    peaks: Vec<(f64, f64)>,
    cannot_scan: bool,
}

impl Fake {
    fn note(&self, s: String) -> Result<(), String> {
        self.log.lock().unwrap().push(s);
        Ok(())
    }
}

impl SwarmHost for Fake {
    fn node_info(&self) -> String {
        "fake\nnode".into()
    }
    fn status(&self) -> String {
        "running=0".into()
    }
    fn start(&self) -> Result<(), String> {
        self.note("start".into())
    }
    fn stop(&self) -> Result<(), String> {
        self.note("stop".into())
    }
    fn set_frequency_hz(&self, hz: f64) -> Result<(), String> {
        self.note(format!("freq {hz}"))
    }
    fn set_mode(&self, m: &str) -> Result<(), String> {
        if m == "ADS-B" {
            self.note(format!("mode {m}"))
        } else {
            Err("no such mode".into())
        }
    }
    fn scan_slice(&self, lo: f64, hi: f64, _step: f64) -> Result<Vec<(f64, f64)>, String> {
        if self.cannot_scan {
            return Err("cannot scan".into());
        }
        Ok(self
            .peaks
            .iter()
            .copied()
            .filter(|p| p.0 >= lo && p.0 < hi)
            .collect())
    }
    fn messages_since(&self, since: u64, max: usize) -> Vec<SeqMsg> {
        self.msgs
            .lock()
            .unwrap()
            .iter()
            .filter(|m| m.seq > since)
            .take(max)
            .cloned()
            .collect()
    }
    fn latest_seq(&self) -> u64 {
        self.msgs.lock().unwrap().last().map(|m| m.seq).unwrap_or(0)
    }
    fn tracks(&self) -> Vec<TrackRow> {
        self.tracks.clone()
    }
    fn memories(&self) -> Vec<Mem> {
        self.mems.lock().unwrap().clone()
    }
    fn apply_memories(&self, m: &[Mem]) -> usize {
        merge_memories(&mut self.mems.lock().unwrap(), m).added
    }
}

fn seq_msg(seq: u64, text: &str) -> SeqMsg {
    SeqMsg {
        seq,
        m: Msg {
            kind: "aprs".into(),
            text: text.into(),
            node_id: String::new(),
            time_ms: NOW,
        },
    }
}

fn mem(key: &str, name: &str, t: i64) -> Mem {
    Mem {
        key: key.into(),
        name: name.into(),
        mode: "fm".into(),
        freq_hz: 145.5e6,
        note: "a note".into(),
        modified_ms: t,
        deleted: false,
    }
}

#[test]
fn frames_refuse_tampering_replay_and_reorder() {
    let (nc, ns) = ("a".repeat(32), "b".repeat(32));
    let mut c = ControlSession::new(TOKEN, &nc, &ns, true);
    let mut s = ControlSession::new(TOKEN, &nc, &ns, false);
    let f1 = c.seal(b"status").unwrap();
    assert_eq!(f1.len(), 8 + 6 + 32);
    assert!(
        !f1.windows(6).any(|w| w == b"status"),
        "the frame does not hold the plain text"
    );
    assert_eq!(s.open(&f1).as_deref(), Some(&b"status"[..]));
    let f2 = s.seal(b"OK reply").unwrap();
    assert_eq!(c.open(&f2).as_deref(), Some(&b"OK reply"[..]));
    assert!(s.open(&f1).is_none(), "replay");
    let (f3, f4) = (c.seal(b"a").unwrap(), c.seal(b"b").unwrap());
    assert!(s.open(&f4).is_none(), "out of order");
    assert!(s.open(&f3).is_some() && s.open(&f4).is_some());
    for at in [0, 8, 9, 20] {
        let mut bad = c.seal(b"x-data").unwrap();
        bad[at] ^= 1;
        let mut s2 = ControlSession::new(TOKEN, &nc, &ns, false);
        assert!(s2.open(&bad).is_none(), "a changed byte at {at}");
    }
    // Another token, and the two directions, have other keys.
    let mut other = ControlSession::new("ffffffffffffffffffffffff", &nc, &ns, false);
    let mut c2 = ControlSession::new(TOKEN, &nc, &ns, true);
    let f = c2.seal(b"status").unwrap();
    assert!(other.open(&f).is_none());
    assert!(
        ControlSession::new(TOKEN, &nc, &ns, true)
            .open(&f)
            .is_none()
    );
    assert!(c2.seal(&vec![0u8; MAX_PLAIN + 1]).is_none());
    assert!(c2.seal(&[]).is_some_and(|f| f.len() == 40));
    assert!(
        frame_length_ok(40) && !frame_length_ok(39) && !frame_length_ok(40 + MAX_PLAIN as u32 + 1)
    );
    assert_eq!(frame_with_length(&[7; 258])[..4], [0, 0, 1, 2]);
}

#[test]
fn commands_parse_strictly() {
    let c = parse_command("set_mode  ADS-B  extra\nbody\nline2").unwrap();
    assert_eq!(
        (c.name.as_str(), c.args.len(), c.body.as_str()),
        ("set_mode", 2, "body\nline2")
    );
    for (bad, why) in [
        ("", "size"),
        ("Status", "name"),
        ("set-mode x", "name"),
        ("status\ta", "control character"),
        (" ", "words"),
    ] {
        assert_eq!(parse_command(bad), Err(why), "{bad:?}");
    }
    assert_eq!(
        parse_command(&format!("status {}", "a".repeat(65))),
        Err("argument too long")
    );
    assert_eq!(
        parse_command(&format!("status{}", " a".repeat(12))),
        Err("words")
    );
    assert_eq!(parse_command(&"x".repeat(MAX_PLAIN + 1)), Err("size"));
}

#[test]
fn run_command_obeys_the_whitelist() {
    let h = Fake {
        peaks: vec![(100.1e6, -30.0), (145.5e6, -50.0)],
        ..Default::default()
    };
    let run = |r: &str| run_command(&h, r);
    assert_eq!(run("status"), "OK running=0");
    assert_eq!(run("nodeinfo"), "OK fake node", "one line only");
    assert_eq!(run("start"), "OK");
    assert_eq!(run("set_frequency 145500000"), "OK");
    assert_eq!(run("set_frequency"), "ERR need one frequency in Hz");
    assert_eq!(run("set_frequency -5"), "ERR need one frequency in Hz");
    assert_eq!(run("set_frequency 1e13"), "ERR need one frequency in Hz");
    assert_eq!(run("set_mode ADS-B"), "OK");
    assert_eq!(run("set_mode nothing"), "ERR no such mode");
    assert_eq!(run("set_gain 30"), "ERR not supported on this node");
    assert_eq!(run("set_rate 2400000"), "ERR not supported on this node");
    assert_eq!(
        run("scan_slice 100000000 101000000 25000"),
        "OK\n100100000\t-30.00\n"
    );
    assert_eq!(
        run("scan_slice 100000000 99000000 25000"),
        "ERR need lo hi step in Hz"
    );
    assert_eq!(
        run("scan_slice 0 1000000000000 1"),
        "ERR need lo hi step in Hz",
        "too many steps"
    );
    assert_eq!(
        run("scan_slices 25000\n100000000\t101000000\n\n145000000\t146000000\n"),
        "OK\n100100000\t-30.00\n145500000\t-50.00\n"
    );
    assert_eq!(run("scan_slices 25000\n"), "ERR no slices");
    assert_eq!(run("scan_slices 25000\n5\t1\n"), "ERR bad slice");
    assert_eq!(run("scan_slices 0\n1\t5\n"), "ERR need the step in Hz");
    for no in [
        "transmit 145500000",
        "ptt on",
        "keys",
        "settings set x y",
        "tokens",
        "pair",
        "tx_start",
    ] {
        assert_eq!(run(no), "ERR not allowed", "{no}");
    }
    assert_eq!(run("STATUS"), "ERR bad request");
    assert_eq!(
        *h.log.lock().unwrap(),
        ["start", "freq 145500000", "mode ADS-B"]
    );
    let no_scan = Fake {
        cannot_scan: true,
        ..Default::default()
    };
    assert_eq!(run_command(&no_scan, "scan_slice 1 2 1"), "ERR cannot scan");
}

#[test]
fn text_formats_round_trip_and_drop_bad_lines() {
    let msgs = [
        seq_msg(7, "N0CALL>APRS:\thello\nworld"),
        seq_msg(8, "second"),
    ];
    let text = serialize_msgs(&msgs);
    assert_eq!(
        text,
        format!("7\taprs\t{NOW}\tN0CALL>APRS: hello world\n8\taprs\t{NOW}\tsecond\n")
    );
    let back = parse_msgs(
        &format!("{text}junk\nx\taprs\t1\tt\n9\taprs\t1\t\n10\taprs\t-1\tt\n"),
        "n1",
        500,
    );
    assert_eq!(back.len(), 2);
    assert_eq!((back[1].seq, back[1].m.node_id.as_str()), (8, "n1"));
    assert_eq!(parse_msgs(&text, "n1", 1).len(), 1);

    let mems = [
        mem("m145500000_fm", "Local repeater", 5),
        Mem {
            deleted: true,
            ..mem("k2", "x", 9)
        },
    ];
    let text = serialize_mems(&mems);
    assert_eq!(parse_mems(&text, 100), mems);
    assert!(
        parse_mems(
            "bad key!\tn\tfm\t1\t\t1\t0\nk\tn\tfm\tx\t\t1\t0\nk\tn\tfm\t1\t\t1\t2\n",
            100
        )
        .is_empty()
    );

    let tracks = [TrackRow {
        kind: "adsb".into(),
        id: "4840D6".into(),
        lat: 52.123456,
        lon: -4.5,
        time_ms: NOW,
    }];
    let text = serialize_tracks(&tracks);
    assert_eq!(text, format!("adsb\t4840D6\t52123456\t-4500000\t{NOW}\n"));
    assert_eq!(parse_tracks(&text, 10), tracks);
    assert_eq!(
        parse_hits(
            "100100000\t-30.00\n0\t1\nabc\t1\n1e13\t1\n5\t2\textra\n",
            100
        ),
        [(100.1e6, -30.0)]
    );
    // A reply stays inside one frame.
    let many: Vec<SeqMsg> = (0..5000).map(|k| seq_msg(k, &"x".repeat(100))).collect();
    assert!(serialize_msgs(&many).len() <= 60_000);
}

/// Nodes by id; a missing node does not answer.
fn requester<'a>(
    nodes: &'a HashMap<&'static str, Fake>,
) -> impl Fn(&str, &str) -> Option<String> + 'a {
    move |id, req| nodes.get(id).map(|h| run_command(h, req))
}

#[test]
fn pooled_results_and_tracks() {
    let mut nodes = HashMap::new();
    let a = Fake {
        tracks: vec![
            TrackRow {
                kind: "adsb".into(),
                id: "4840D6".into(),
                lat: 52.0,
                lon: 4.0,
                time_ms: NOW,
            },
            TrackRow {
                kind: "adsb".into(),
                id: "bad id".into(),
                lat: 1.0,
                lon: 1.0,
                time_ms: NOW,
            },
        ],
        ..Default::default()
    };
    *a.msgs.lock().unwrap() = vec![seq_msg(1, "one"), seq_msg(2, "two"), seq_msg(3, "ONE")];
    nodes.insert("a", a);
    let rq = requester(&nodes);
    let mut merger = MessageMerger::default();
    let mut since = 0;
    assert_eq!(pull_results(&rq, "a", &mut since, &mut merger, NOW), Ok(2));
    assert_eq!(since, 3);
    assert_eq!(merger.rows()[0].nodes, ["a"]);
    assert_eq!(pull_results(&rq, "a", &mut since, &mut merger, NOW), Ok(0));
    // The node restarted (its newest number is below ours): start again.
    since = 50;
    assert_eq!(pull_results(&rq, "a", &mut since, &mut merger, NOW), Ok(0));
    assert_eq!(since, 0);
    assert_eq!(
        pull_results(&rq, "gone", &mut since, &mut merger, NOW),
        Err("no answer".into())
    );
    let mut board = TrackBoard::default();
    assert_eq!(pull_tracks(&rq, "a", &mut board, NOW), Ok(1));
    assert_eq!(board.list()[0].node_id, "a");
}

#[test]
fn coordinated_scan_with_failing_and_lying_nodes() {
    let cap = |id: &str| Cap {
        id: id.into(),
        min_hz: 24e6,
        max_hz: 1700e6,
        bw_hz: 2e6,
        load: 0,
    };
    let mut nodes = HashMap::new();
    // "a" reports a hit of its own slices and one far outside them (a lie).
    nodes.insert(
        "a",
        Fake {
            peaks: vec![(88.3e6, -40.0)],
            ..Default::default()
        },
    );
    nodes.insert(
        "b",
        Fake {
            cannot_scan: true,
            ..Default::default()
        },
    );
    let lying = |id: &str, req: &str| -> Option<String> {
        let r = nodes.get(id).map(|h| run_command(h, req))?;
        Some(if id == "a" && r.starts_with("OK") {
            format!("{r}433920000\t-10.00\n")
        } else {
            r
        })
    };
    let out = coordinate_scan(
        &lying,
        88e6,
        108e6,
        100e3,
        &[cap("a"), cap("b"), cap("c")],
        5e3,
    )
    .unwrap();
    assert_eq!(out.hits.len(), 1, "the hit outside the slices is dropped");
    assert_eq!(
        (out.hits[0].freq_hz, out.hits[0].nodes.as_slice()),
        (88.3e6, &["a".to_string()][..])
    );
    assert_eq!(out.failed, ["b", "c"]);
    let lost: f64 = out.uncovered.iter().map(|u| u.1 - u.0).sum();
    assert!(
        (12e6..14e6).contains(&lost),
        "the slices of b and c are not covered: {lost}"
    );
    assert!(coordinate_scan(&lying, 108e6, 88e6, 100e3, &[cap("a")], 5e3).is_err());
}

#[test]
fn memory_sync_makes_both_sides_equal() {
    let mut nodes = HashMap::new();
    let remote = Fake::default();
    *remote.mems.lock().unwrap() = vec![mem("a", "remote a", 20), mem("r", "only remote", 1)];
    nodes.insert("n", remote);
    let rq = requester(&nodes);
    let mut local = vec![mem("a", "local a", 10), mem("l", "only local", 1)];
    let st = sync_memories(&rq, "n", &mut local).unwrap();
    assert_eq!((st.added, st.updated, st.kept), (1, 1, 0));
    let names = |v: &[Mem]| {
        let mut n: Vec<String> = v.iter().map(|m| m.name.clone()).collect();
        n.sort();
        n
    };
    assert_eq!(names(&local), ["only local", "only remote", "remote a"]);
    assert_eq!(names(&nodes["n"].mems.lock().unwrap()), names(&local));
    assert_eq!(
        sync_memories(&rq, "gone", &mut local),
        Err("no answer".into())
    );
}

fn server(host: Arc<Fake>) -> SwarmCtlServer {
    let mut s = SwarmCtlServer::new(host);
    s.start(0, true).unwrap();
    s
}

#[test]
fn tcp_pairing_and_control_on_loopback() {
    let host = Arc::new(Fake::default());
    let mut srv = server(host.clone());
    let port = srv.port();
    assert!(port != 0 && srv.status().listening);
    let paired: Arc<Mutex<Vec<String>>> = Arc::default();
    let p2 = paired.clone();
    srv.set_on_paired(move |token, _peer| p2.lock().unwrap().push(token.to_string()));

    // No offer: pairing fails. A wrong code fails. The right code gives the token of the server.
    let code = new_pairing_code(&mut system_random());
    assert!(swarm_pair("127.0.0.1", port, &code).is_err());
    let code = srv.start_pairing();
    assert!(
        swarm_pair("127.0.0.1", port, "not a code")
            .unwrap_err()
            .contains("32 letters")
    );
    assert!(swarm_pair("127.0.0.1", port, &new_pairing_code(&mut system_random())).is_err());
    let token = swarm_pair("127.0.0.1", port, &code.to_lowercase()).unwrap();
    assert_eq!(*paired.lock().unwrap(), std::slice::from_ref(&token));
    assert!(
        swarm_pair("127.0.0.1", port, &code).is_err(),
        "the code works once"
    );
    assert_eq!(
        srv.tokens(),
        [(token.clone(), "paired 127.0.0.1".to_string())]
    );

    let mut c = SwarmClient::new();
    assert!(c.request("status").is_err());
    c.connect("127.0.0.1", port, &token).unwrap();
    assert_eq!(c.request("status").unwrap(), "OK running=0");
    assert_eq!(c.request("set_frequency 100000000").unwrap(), "OK");
    assert_eq!(c.request("transmit").unwrap(), "ERR not allowed");
    assert_eq!(*host.log.lock().unwrap(), ["freq 100000000"]);
    assert_eq!(srv.status().sessions, 1);

    // An unknown token gets no session.
    let mut bad = SwarmClient::new();
    assert!(
        bad.connect("127.0.0.1", port, "ffffffffffffffffffffffff")
            .unwrap_err()
            .contains("pair again")
    );
    // Faster than the limit: the burst passes, then "rate limited".
    let replies: Vec<String> = (0..60).map(|_| c.request("status").unwrap()).collect();
    assert!(replies.iter().any(|r| r == "ERR rate limited") && replies[0] == "OK running=0");
    // A revoked token ends the open session.
    assert!(srv.revoke("paired 127.0.0.1"));
    assert!(c.request("status").is_err() && !c.connected());
    assert!(c.connect("127.0.0.1", port, &token).is_err());
    assert!(srv.status().rejected >= 3);
    srv.stop();
    assert!(!srv.status().listening);
    assert!(std::net::TcpStream::connect(("127.0.0.1", port)).is_err());
}

#[test]
fn tcp_server_survives_bad_clients() {
    let srv = server(Arc::new(Fake::default()));
    srv.add_token(TOKEN, "test");
    let port = srv.port();
    let raw = |bytes: &[u8]| {
        let mut s = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.set_read_timeout(Some(std::time::Duration::from_secs(5)))
            .unwrap();
        s.write_all(bytes).unwrap();
        let mut out = Vec::new();
        let _ = s.read_to_end(&mut out);
        String::from_utf8_lossy(&out).into_owned()
    };
    assert_eq!(raw(b"GET / HTTP/1.1\r\n\r\n"), "");
    assert_eq!(raw(&[b'x'; 5000]), "");
    assert_eq!(
        raw(b"OACTL1 HELLO 0000000000000000 00000000000000000000000000000000\n"),
        "OACTL1 ERR unknown\n"
    );
    assert_eq!(
        raw(b"OAPAIR1 HELLO 00112233445566778899aabbccddeeff\n"),
        "OAPAIR1 ERR not pairing\n"
    );
    // A good hello, then a frame that is too long, then a frame with a wrong tag: the session ends each time.
    for frame in [
        &[0xFFu8, 0xFF, 0xFF, 0xFF][..],
        &[&[0, 0, 0, 40][..], &[0u8; 40][..]].concat()[..],
    ] {
        let hello = format!("OACTL1 HELLO {} {}\n", key_id_of(TOKEN), "0".repeat(32));
        let reply = raw(&[hello.as_bytes(), frame].concat());
        assert!(
            reply.starts_with("OACTL1 CHAL ") && reply.len() == 12 + 32 + 1,
            "{reply:?}"
        );
    }
    // The server still serves a good client.
    let mut c = SwarmClient::new();
    c.connect("127.0.0.1", port, TOKEN).unwrap();
    assert_eq!(c.request("status").unwrap(), "OK running=0");
    drop(srv);
}

#[test]
fn discovery_is_off_until_started() {
    let net = SwarmNet::new();
    assert!(!net.stats().running && net.nodes().is_empty());
    for f in private_interfaces() {
        assert!(is_private_ipv4(f.ip) && (f.ip >> 24) != 127);
    }
}
