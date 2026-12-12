// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `AUDIT_SEED=1`: the app starts with data in the Calls, Decodes, Text,
//! Images and Tables tabs, so the buttons of their rows can be clicked.
//! Made-up content (no real addresses or recordings).

use super::*;
use rusty_air_sdr_core::{ImageOut, TableOut};
use std::time::{Duration, SystemTime};

pub(super) fn on() -> bool {
    std::env::var("AUDIT_SEED").is_ok()
}

fn decodes() -> Vec<Decode> {
    // the same times in every probe of a run (the time is the label of a row): the minute before
    let now = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH).unwrap_or_default().as_secs();
    let t0 = SystemTime::UNIX_EPOCH + Duration::from_secs(now / 600 * 600 - 60);
    let at = |s: u64, d: Decode| {
        let mut d = d;
        d.time = t0 + Duration::from_secs(s);
        d
    };
    let p25 = |s: &str| Decode::new(ModeId("p25"), s).field("nac", "3D0").field("kind", "group").field("source", 1001).field("destination", 10);
    vec![
        at(0, p25("group call 1001 -> TG 10")),
        at(4, p25("end of group call").field("voice_frames", 200).field("errors_pct", "1.0").field("duration_s", "4.0")),
        at(6, p25("group call 1002 -> TG 20, encrypted").field("destination", 20).field("source", 1002).field("encrypted", "yes")),
        at(8, Decode::new(ModeId("dmr"), "CSBK aloha").field("cc", 1)),
        at(9, Decode::new(ModeId("dmr"), "data header").field("cc", 1).field("slot", 2)),
    ]
}

/// Fill the output tabs of a new app.
pub(super) fn fill(app: &mut RustyAirSdrApp) {
    let d = decodes();
    app.calls.push(&d);
    app.decodes.log.extend(d);
    app.text.push(vec![
        TextOut { channel: "rx".into(), text: "CQ CQ DE TEST\n".into() },
        TextOut { channel: "page 100".into(), text: "seeded page\n".into() },
    ]);
    let image = ImageOut { key: "seed".into(), title: "Seeded picture".into(), width: 4, height: 4, rgba: vec![200; 64], partial: false };
    let table = TableOut {
        key: "seed".into(),
        title: "Seeded table".into(),
        columns: vec!["name".into(), "value".into()],
        rows: vec![vec!["a".into(), "1".into()], vec!["b".into(), "2".into()]],
    };
    let snap = Snapshot { images: Arc::new(vec![Arc::new(image)]), tables: Arc::new(vec![Arc::new(table)]), ..(*app.snap).clone() };
    app.snap = Arc::new(snap);
}

/// Files of a used install, after the probe's clean start: `AUDIT_SEED_DIR`
/// (a copy of a data folder, history and sessions) and three memories.
pub(super) fn files() {
    let root = rusty_air_sdr_store::default_root();
    if let Ok(dir) = std::env::var("AUDIT_SEED_DIR") {
        copy_dir(std::path::Path::new(&dir), &root);
    }
    use rusty_air_sdr_store::memory::{DupPolicy, Memory, MemoryBank};
    let mut b = MemoryBank::default();
    for (n, f, m) in [("Seed FM", 98_000_000, "fm"), ("Seed AIS", 161_975_000, "ais"), ("Seed PMR", 446_006_250, "nfm")] {
        b.add(Memory::new(n, f, m), DupPolicy::Keep, 100);
    }
    let _ = std::fs::create_dir_all(&root);
    let _ = b.save(&root.join("memories.json"));
}

fn copy_dir(from: &std::path::Path, to: &std::path::Path) {
    let Ok(rd) = std::fs::read_dir(from) else { return };
    let _ = std::fs::create_dir_all(to);
    for e in rd.flatten() {
        let (src, dst) = (e.path(), to.join(e.file_name()));
        if src.is_dir() {
            copy_dir(&src, &dst);
        } else {
            let _ = std::fs::copy(&src, &dst);
        }
    }
}
