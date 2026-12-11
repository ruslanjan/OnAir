// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::TempDir;
use rusty_air_sdr_core::ModeId;

#[test]
fn tap_sessions_and_decodes() {
    let d = TempDir::new("store");
    let store = HistoryStore::open(StoreConfig::new(d.path())).unwrap();
    let mut tap = store.feed();
    tap.tuned("ais", 161.975e6);
    tap.started();
    for k in 0..5 {
        let dec = Decode::new(ModeId("ais"), format!("ship {k}")).field("mmsi", k);
        tap.decode(&dec);
    }
    tap.tuned("adsb", 1090e6);
    let dec = Decode::new(ModeId("adsb"), "plane");
    tap.decode(&dec);
    tap.stopped();
    assert!(store.flush(Duration::from_secs(5)));

    let sess = store.sessions();
    assert_eq!(sess.len(), 2);
    assert_eq!(sess[1].mode, "ais");
    assert_eq!(sess[1].decodes, 5);
    assert!(!sess[1].active());
    assert_eq!(sess[0].mode, "adsb");
    assert_eq!(sess[0].decodes, 1);
    assert!((sess[1].hz - 161.975e6).abs() < 1.0);

    let p = store.query(&Query {
        session: sess[1].id,
        ..Default::default()
    });
    assert_eq!(p.total, 5);
    assert_eq!(p.records[0].hz, Some(161.975e6));
    assert_eq!(store.stats().written, 6);

    // star, note, delete with decodes
    store.edit_session(sess[1].id, Some("harbour".into()), Some(true));
    store.delete_sessions(vec![sess[0].id], true);
    assert!(store.flush(Duration::from_secs(5)));
    let s2 = store.sessions();
    assert_eq!(s2.len(), 1);
    assert_eq!(s2[0].note, "harbour");
    assert_eq!(store.query(&Query::default()).total, 5);

    // logging off: nothing is kept
    store.set_logging(false);
    tap.started();
    tap.decode(&dec);
    assert!(store.flush(Duration::from_secs(5)));
    assert_eq!(store.query(&Query::default()).total, 5);
    drop(tap);
    drop(store);

    // a new open sees the same, and the async query works
    let store = HistoryStore::open(StoreConfig::new(d.path())).unwrap();
    assert_eq!(store.sessions().len(), 1);
    let rx = store.query_async(Query::default());
    let p = rx.recv_timeout(Duration::from_secs(5)).unwrap();
    assert_eq!(p.total, 5);
    assert_eq!(store.stats().records, 5);
}

#[test]
fn full_queue_drops_and_counts() {
    let d = TempDir::new("storeq");
    let mut cfg = StoreConfig::new(d.path());
    cfg.queue = 16;
    let store = HistoryStore::open(cfg).unwrap();
    let mut tap = store.feed();
    let dec = Decode::new(ModeId("ais"), "x");
    let t0 = Instant::now();
    for _ in 0..20_000 {
        tap.decode(&dec);
    }
    // the tap never waits for the disk
    assert!(t0.elapsed() < Duration::from_secs(2));
    assert!(store.flush(Duration::from_secs(10)));
    let s = store.stats();
    assert_eq!(s.enqueued + s.dropped, 20_000);
    assert_eq!(s.written, s.enqueued);
}
