// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::TempDir;

fn rec(t: i64, mode: &str, s: &str) -> Record {
    Record {
        t,
        mode: mode.into(),
        sess: 0,
        hz: Some(162e6),
        s: s.into(),
        f: vec![("mmsi".into(), format!("{}", t % 1000))],
        pos: None,
    }
}

const T0: i64 = 1_792_658_400_000; // 2026-10-22T08:40:00Z

#[test]
fn hundred_thousand_round_trip() {
    let d = TempDir::new("hist100k");
    let mut h = History::open(d.path()).unwrap();
    let mut batch = Vec::new();
    for i in 0..100_000i64 {
        let mut r = rec(T0 + i * 2_500, if i % 3 == 0 { "ais" } else { "adsb" }, "x");
        r.s = format!("msg {i}");
        if i % 10 == 0 {
            r.pos = Some((54.0 + (i % 7) as f64 * 0.01, 25.0));
        }
        batch.push(r);
        if batch.len() == 1000 {
            h.append(&batch).unwrap();
            batch.clear();
        }
    }
    assert_eq!(h.totals().0, 100_000);
    // 250 000 s from 08:40 UTC: four days
    assert_eq!(h.days().len(), 4);

    // all of it, oldest first, in pages
    let mut seen = 0;
    let mut q = Query {
        oldest_first: true,
        limit: 40_000,
        ..Default::default()
    };
    loop {
        q.offset = seen;
        let p = query(d.path(), &q);
        assert_eq!(p.total, 100_000);
        for (k, r) in p.records.iter().enumerate() {
            assert_eq!(r.s, format!("msg {}", seen + k));
        }
        seen += p.records.len();
        if p.records.is_empty() || seen == 100_000 {
            break;
        }
    }
    assert_eq!(seen, 100_000);

    // all of it at once, past any page limit, in time order
    let mut last = 0;
    let n = for_each_match(
        d.path(),
        &Query {
            oldest_first: true,
            limit: 10,
            ..Default::default()
        },
        |r| {
            assert!(r.t > last);
            last = r.t;
            Ok::<(), ()>(())
        },
    );
    assert_eq!(n, Ok(100_000));
    let ais = for_each_match(
        d.path(),
        &Query {
            mode: "ais".into(),
            ..Default::default()
        },
        |_| Ok::<(), ()>(()),
    );
    assert_eq!(ais, Ok(33_334));
    let mut k = 0;
    let stop = for_each_match(d.path(), &Query::default(), |_| {
        k += 1;
        if k == 5 { Err("full") } else { Ok(()) }
    });
    assert_eq!((stop, k), (Err("full"), 5));

    // filters
    let p = query(
        d.path(),
        &Query {
            mode: "ais".into(),
            limit: 10,
            ..Default::default()
        },
    );
    assert_eq!(p.total, 33_334);
    assert_eq!(p.records[0].s, "msg 99999");
    let p = query(
        d.path(),
        &Query {
            text: "MSG 4242".into(),
            ..Default::default()
        },
    );
    assert_eq!(p.total, 20); // 4242, 42420..42429, x4242
    let p = query(
        d.path(),
        &Query {
            pos_only: true,
            since: T0,
            until: T0 + 2_500 * 99,
            ..Default::default()
        },
    );
    assert_eq!(p.total, 10);

    // the index is used again on the next open
    drop(h);
    let h = History::open(d.path()).unwrap();
    assert_eq!(h.totals().0, 100_000);
}

#[test]
fn damaged_file() {
    let d = TempDir::new("histdmg");
    let mut h = History::open(d.path()).unwrap();
    h.append(&[rec(T0, "ais", "one"), rec(T0 + 1, "ais", "two")])
        .unwrap();
    // garbage lines and a line cut by a crash
    let p = h.day_path(util::day_of(T0));
    let mut f = std::fs::OpenOptions::new().append(true).open(&p).unwrap();
    f.write_all(b"not json\n{\"t\":5,\"mode\n\xff\xfe\n{\"t\":1792658400002,\"mo")
        .unwrap();
    drop(f);
    drop(h);
    // the index no longer agrees: the file is read again
    let mut h = History::open(d.path()).unwrap();
    let info = &h.days()[&util::day_of(T0)];
    assert_eq!(info.count, 2);
    assert_eq!(info.damaged, 4);
    h.append(&[rec(T0 + 3, "ais", "three")]).unwrap();
    let page = query(d.path(), &Query::default());
    let s: Vec<&str> = page.records.iter().map(|r| r.s.as_str()).collect();
    assert_eq!(s, ["three", "two", "one"]);
    assert_eq!(page.damaged, 4);
    // an empty and a missing folder
    assert_eq!(query(&d.path().join("none"), &Query::default()).total, 0);
}

#[test]
fn retention_by_age_and_size() {
    let d = TempDir::new("histret");
    let mut h = History::open(d.path()).unwrap();
    for k in 0..10 {
        h.append(&[rec(T0 + k * DAY_MS, "ais", &"y".repeat(1000))])
            .unwrap();
    }
    let now = T0 + 9 * DAY_MS;
    assert_eq!(
        h.apply_retention(
            &Retention {
                max_days: 7,
                max_bytes: 0
            },
            now
        ),
        3
    );
    assert_eq!(h.days().len(), 7);
    let per = h.days().values().next().unwrap().bytes;
    assert_eq!(
        h.apply_retention(
            &Retention {
                max_days: 0,
                max_bytes: per * 2
            },
            now
        ),
        5
    );
    assert_eq!(
        h.days().keys().copied().collect::<Vec<_>>(),
        vec![util::day_of(now) - 1, util::day_of(now)]
    );
    // the newest day stays even over the cap
    h.apply_retention(
        &Retention {
            max_days: 0,
            max_bytes: 1,
        },
        now,
    );
    assert_eq!(h.days().len(), 1);
    assert_eq!(day_files(d.path()).len(), 1);
}

#[test]
fn remove_session_records() {
    let d = TempDir::new("histsess");
    let mut h = History::open(d.path()).unwrap();
    let mut a = rec(T0, "ais", "a");
    a.sess = 7;
    let mut b = rec(T0 + 1, "ais", "b");
    b.sess = 8;
    h.append(&[a, b]).unwrap();
    assert_eq!(h.remove_sessions(&[7]).unwrap(), 1);
    let p = query(d.path(), &Query::default());
    assert_eq!(p.records.len(), 1);
    assert_eq!(p.records[0].sess, 8);
    assert_eq!(h.totals().0, 1);
}

#[test]
fn decode_round_trip() {
    let dec = Decode::new(ModeId("ais"), "hello")
        .field("mmsi", 123456789)
        .at(54.5, 25.25);
    let r = Record::from_decode(&dec, 3, Some(161.975e6));
    let line = serde_json::to_string(&r).unwrap();
    let back: Record = serde_json::from_str(&line).unwrap();
    assert_eq!(back, r);
    let d2 = back.to_decode();
    assert_eq!(d2.mode, ModeId("ais"));
    assert_eq!(d2.position, Some((54.5, 25.25)));
    assert_eq!(util::ms_of(d2.time), util::ms_of(dec.time));
    assert_eq!(back.ident(), Some("123456789"));
}
