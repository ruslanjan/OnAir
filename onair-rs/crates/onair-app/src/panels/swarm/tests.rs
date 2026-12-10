// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the LAN swarm panel. No test opens a socket on the network.

use super::host::*;
use super::*;
use onair_core::{Decode, ModeId, Station};
use onair_engine::Snapshot;
use onair_remote::swarm::{Mem, run_command};

fn temp_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rustyair-swarm-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

#[test]
fn the_book_file_round_trips_and_keeps_its_id() {
    let dir = temp_dir("book");
    let path = dir.join("swarm.txt");
    let mut b = Book::load(&path);
    assert!(is_id(&b.own_id), "a new id is made");
    assert_eq!(Book::load(&path).own_id, b.own_id, "and it stays");
    b.ins.push((
        "paired 192.168.1.7".into(),
        "0123456789abcdef01234567".into(),
    ));
    b.outs.push(Paired {
        node_id: "00112233445566aa".into(),
        name: "Shack\tPi".into(),
        token: "fedcba9876543210fedcba98".into(),
    });
    b.save(&path);
    let back = Book::load(&path);
    assert_eq!(back.ins, b.ins);
    assert_eq!(back.outs[0].name, "Shack Pi");
    assert_eq!(back.outs[0].token, b.outs[0].token);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(
            std::fs::metadata(&path).unwrap().permissions().mode() & 0o777,
            0o600,
            "the tokens are secrets"
        );
    }
    // The C++ file format is the same: "id <hex>" then tab-separated rows.
    let cpp = Book::parse(
        "id 0123456789abcdef\nin\tpaired 10.0.0.2\ttok1\nout\taaaaaaaaaaaaaaaa\tOnAir-aaaa\ttok2\njunk line\n",
    );
    assert_eq!(
        (cpp.own_id.as_str(), cpp.ins.len(), cpp.outs.len()),
        ("0123456789abcdef", 1, 1)
    );
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn the_host_queues_controls_and_never_reaches_transmit() {
    let h = AppHost::new(temp_dir("host"));
    assert_eq!(run_command(&h, "start"), "OK");
    assert_eq!(run_command(&h, "set_frequency 145500000"), "OK");
    assert_eq!(run_command(&h, "set_mode ADS-B"), "OK");
    assert_eq!(run_command(&h, "set_mode ais"), "OK", "a mode id works too");
    assert_eq!(run_command(&h, "set_mode no such mode"), "ERR no such mode");
    assert_eq!(run_command(&h, "set_gain 30"), "OK");
    assert_eq!(
        run_command(&h, "set_rate 10"),
        "ERR need a rate of 1000 Hz or more"
    );
    assert_eq!(
        run_command(&h, "scan_slice 1 2 1"),
        "ERR this node cannot scan yet"
    );
    for no in ["transmit", "tx_start", "ptt", "keys", "settings"] {
        assert_eq!(run_command(&h, no), "ERR not allowed");
    }
    assert_eq!(
        h.state().controls,
        [
            Ctl::Start,
            Ctl::Frequency(145.5e6),
            Ctl::Mode(ModeId("adsb")),
            Ctl::Mode(ModeId("ais")),
            Ctl::Gain(30.0)
        ]
    );
    h.state().running = true;
    assert_eq!(run_command(&h, "start"), "ERR already running");
    // The queue has a limit: a fast peer cannot fill the memory.
    let replies: Vec<String> = (0..40).map(|_| run_command(&h, "stop")).collect();
    assert_eq!(replies.last().unwrap(), "ERR too many requests waiting");
    assert_eq!(h.state().controls.len(), 32);
}

#[test]
fn the_host_serves_its_own_decodes_and_tracks() {
    let h = AppHost::new(temp_dir("decodes"));
    let plane = Decode {
        position: Some((52.1, 4.9)),
        ..Decode::new(ModeId("adsb"), "4840D6 KLM123 FL350").field("icao", "4840D6")
    };
    let ship = Decode {
        position: Some((51.9, 4.1)),
        ..Decode::new(ModeId("ais"), "244123456 under way").field("mmsi", "244123456")
    };
    let other = Decode {
        position: Some((1.0, 1.0)),
        ..Decode::new(ModeId("aprs"), "N0CALL>APRS:hello")
    };
    h.add_decodes(&[
        plane.clone(),
        ship,
        other,
        Decode::new(ModeId("aprs"), "  "),
    ]);
    h.add_decodes(&[plane]);
    let msgs = h.messages_since(0, 100);
    assert_eq!(msgs.len(), 4);
    assert_eq!((msgs[0].seq, msgs[0].m.kind.as_str()), (1, "ads-b"));
    assert_eq!(h.latest_seq(), 4);
    assert_eq!(h.messages_since(3, 100).len(), 1);
    let mut tracks = h.tracks();
    tracks.sort_by(|a, b| a.kind.cmp(&b.kind));
    assert_eq!(
        tracks
            .iter()
            .map(|t| (t.kind.as_str(), t.id.as_str()))
            .collect::<Vec<_>>(),
        [("adsb", "4840D6"), ("ais", "244123456")]
    );
    assert_eq!(kind_of("DSC / NAVTEX 2.0"), "dsc---navtex-2-0");
    assert_eq!(kind_of("!!!"), "other");
    assert_eq!(mem_key(145_500_000, "nfm-1"), "m145500000_nfm1");
}

#[test]
fn memories_from_a_peer_wait_for_the_panel() {
    let dir = temp_dir("mems");
    let mut bank = onair_store::memory::MemoryBank::default();
    bank.add(
        onair_store::memory::Memory::new("Repeater", 145_750_000, "nfm"),
        onair_store::memory::DupPolicy::Keep,
        1_700_000_000,
    );
    bank.save(&dir.join("memories.json")).unwrap();
    let h = AppHost::new(dir.clone());
    let own = h.memories();
    assert_eq!(own.len(), 1);
    assert_eq!(
        (own[0].key.as_str(), own[0].modified_ms),
        ("m145750000_nfm", 1_700_000_000_000)
    );
    let m = |key: &str, hz: f64, deleted: bool| Mem {
        key: key.into(),
        name: "x".into(),
        mode: "nfm".into(),
        freq_hz: hz,
        note: String::new(),
        modified_ms: 5,
        deleted,
    };
    let n = h.apply_memories(&[
        m("a", 145_750_000.0, false),
        m("b", 433_500_000.0, false),
        m("b", 433_500_000.0, false),
        m("c", 446e6, true),
        m("bad key", 1e6, false),
    ]);
    assert_eq!(
        n, 1,
        "only the memory that this node lacks; a deletion is not applied"
    );
    assert_eq!(h.state().new_mems.len(), 1);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn the_window_shows_the_announce_before_it_is_on() {
    let dir = temp_dir("ui");
    let mut p = SwarmPanel::new(dir.clone());
    p.load(r#"{"name":"Shack Pi","lo_mhz":24.0,"hi_mhz":1766.0}"#);
    p.load("not json");
    assert_eq!(p.s.name, "Shack Pi");
    let saved = p.save().unwrap();
    assert!(saved.contains("Shack Pi"));
    let snap = Snapshot {
        source: "RTL-SDR #0".into(),
        running: true,
        ..Default::default()
    };
    let st = Station::default();
    let src = onair_core::SourceKind::RtlUsb { index: 0 };
    let mut r = crate::panels::Requests::default();
    let mut cx = PanelCtx {
        snapshot: &snap,
        new_decodes: &[],
        new_text: &[],
        mode: ModeId("adsb"),
        center: 1090e6,
        offset: 0.0,
        station: &st,
        identify: None,
        identify_all: false,
        whole_span: false,
        follow_calls: false,
        source: Some(&src),
        new_memories: &[],
        requests: &mut r,
    };
    p.load_book();
    let a = p.describe(&cx);
    assert_eq!(
        (
            a.name.as_str(),
            a.radio.as_str(),
            a.mode.as_str(),
            a.ctl_port
        ),
        ("Shack Pi", "RTL-SDR #0", "ADS-B", 0)
    );
    assert_eq!(
        (a.lo_hz, a.hi_hz, a.summary.as_str()),
        (24e6, 1766e6, "receiving 1090.000 MHz")
    );
    assert!(
        onair_remote::swarm::parse_announce(onair_remote::swarm::encode_announce(&a).as_bytes())
            .is_ok()
    );
    // Draw the window: off, then the preview. Nothing is switched on by drawing.
    let ctx = egui::Context::default();
    for frame in 0..3 {
        p.previewing = frame > 0;
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| p.ui(ui, &mut cx));
        out.textures_delta.clear();
    }
    assert!(!p.on && p.ctl.is_none());
    // The controls of a peer go to the app through the panel's requests.
    p.link.host.state().controls = vec![
        Ctl::Start,
        Ctl::Frequency(100e6),
        Ctl::Mode(ModeId("fm")),
        Ctl::Stop,
    ];
    p.link.host.state().new_mems = vec![Mem {
        key: "k".into(),
        name: "n".into(),
        mode: "fm".into(),
        freq_hz: 100e6,
        ..Default::default()
    }];
    p.run_controls(&mut cx);
    assert!(r.start && r.center == Some(100e6) && r.mode == Some(ModeId("fm")));
    assert!(matches!(r.commands.as_slice(), [Command::Stop]));
    assert_eq!(r.memories.len(), 1);
    assert_eq!(ui::time_text(1_800_000_000_000 + 3_723_000), "09:02:03Z");
    let _ = std::fs::remove_dir_all(dir);
}
