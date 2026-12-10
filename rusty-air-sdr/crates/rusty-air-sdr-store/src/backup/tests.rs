// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::TempDir;

fn e(n: &str, d: &[u8]) -> Entry {
    Entry {
        name: n.into(),
        data: d.to_vec(),
    }
}

#[test]
fn zip_round_trip_and_crc() {
    let v = vec![
        e("a.txt", b"hello"),
        e("dir/b.bin", &[0u8, 1, 2, 255]),
        e("empty", b""),
    ];
    let z = zip_pack(&v);
    assert_eq!(zip_unpack(&z, &Limits::default()).unwrap(), v);
    // the known CRC-32 of "hello"
    assert_eq!(crc32fast::hash(b"hello"), 0x3610_a686);
    // a changed byte of data
    let mut bad = z.clone();
    let p = bad.windows(5).position(|w| w == b"hello").unwrap();
    bad[p] = b'j';
    assert!(
        zip_unpack(&bad, &Limits::default())
            .unwrap_err()
            .contains("checksum")
    );
    // truncation, garbage, empty
    assert!(zip_unpack(&z[..z.len() - 5], &Limits::default()).is_err());
    assert!(zip_unpack(b"nonsense", &Limits::default()).is_err());
    assert!(
        zip_unpack(&zip_pack(&[]), &Limits::default())
            .unwrap()
            .is_empty()
    );
    // limits
    let lim = Limits {
        max_entry_bytes: 4,
        ..Default::default()
    };
    assert!(zip_unpack(&z, &lim).is_err());
}

#[test]
fn zip_refusals() {
    assert!(
        zip_unpack(&zip_pack(&[e("../x", b"1")]), &Limits::default())
            .unwrap_err()
            .contains("unsafe")
    );
    assert!(zip_unpack(&zip_pack(&[e("/abs", b"1")]), &Limits::default()).is_err());
    assert!(
        zip_unpack(&zip_pack(&[e("a", b"1"), e("a", b"2")]), &Limits::default())
            .unwrap_err()
            .contains("twice")
    );
    // a compressed entry: change the method in both headers
    let mut z = zip_pack(&[e("a", b"1")]);
    z[8] = 8;
    let cd = z
        .windows(4)
        .position(|w| w == [0x50, 0x4b, 0x01, 0x02])
        .unwrap();
    z[cd + 10] = 8;
    assert!(
        zip_unpack(&z, &Limits::default())
            .unwrap_err()
            .contains("compressed")
    );
    let mut z = zip_pack(&[e("a", b"1")]);
    z[cd + 8] |= 1;
    assert!(
        zip_unpack(&z, &Limits::default())
            .unwrap_err()
            .contains("encrypted")
    );
}

#[test]
fn paths() {
    assert!(safe_rel_path("a/b.json", 240));
    for bad in [
        "", "/a", "\\a", "a//b", "a/../b", "./a", "a.", "a ", "c:x", "a\\b", "a\u{1}",
    ] {
        assert!(!safe_rel_path(bad, 240), "{bad:?}");
    }
    assert!(restorable_path("memories.json"));
    for bad in [
        "plugins/x.json",
        "x.dll",
        "a/b.SO",
        "lib.so.1",
        "run.sh",
        "x.onairtmp",
    ] {
        assert!(!restorable_path(bad), "{bad}");
    }
    assert_eq!(item_of_path("history/2026-01-01.jsonl"), Some("history"));
    assert_eq!(item_of_path("my.onairpreset"), Some("presets"));
    assert_eq!(item_of_path("sub/my.onairpreset"), None);
    assert_eq!(item_of_path("history/"), None);
    assert_eq!(item_of_path("other.txt"), None);
}

#[test]
fn create_and_restore() {
    let src = TempDir::new("bk-src");
    let r = src.path();
    std::fs::write(r.join("memories.json"), b"{\"memories\":[]}").unwrap();
    std::fs::create_dir_all(r.join("history")).unwrap();
    std::fs::write(r.join("history/2026-01-01.jsonl"), b"{}\n").unwrap();
    std::fs::write(r.join("presets.json"), b"P").unwrap();
    std::fs::write(r.join("unrelated.txt"), b"x").unwrap();
    let (bytes, man) = create(r, &["memories", "history"], "0.1.0", 0).unwrap();
    assert_eq!(man.files.len(), 2);
    let (entries, m2, warn) = open(&bytes, "0.1.0").unwrap();
    assert!(warn.is_none());
    assert_eq!(m2, man);
    assert_eq!(parse_manifest(&write_manifest(&man)), Some(man.clone()));

    let dst = TempDir::new("bk-dst");
    std::fs::write(dst.path().join("memories.json"), b"mine").unwrap();
    let existing: BTreeSet<String> = list_data(dst.path()).into_iter().collect();
    let ids: BTreeSet<String> = ["memories".to_string(), "history".into()].into();
    let plan = plan_restore(&m2, &ids, Mode::Merge, &existing);
    let rep = extract_to(dst.path(), &entries, &plan, true);
    assert_eq!((rep.written, rep.skipped), (1, 1));
    assert!(!dst.path().join("history").exists());
    let rep = extract_to(dst.path(), &entries, &plan, false);
    assert_eq!((rep.written, rep.skipped), (1, 1), "{:?}", rep.errors);
    assert_eq!(
        std::fs::read(dst.path().join("memories.json")).unwrap(),
        b"mine"
    );
    let plan = plan_restore(&m2, &ids, Mode::Replace, &existing);
    extract_to(dst.path(), &entries, &plan, false);
    assert_eq!(
        std::fs::read(dst.path().join("memories.json")).unwrap(),
        b"{\"memories\":[]}"
    );
    assert_eq!(
        std::fs::read(dst.path().join("history/2026-01-01.jsonl")).unwrap(),
        b"{}\n"
    );
}

#[test]
fn manifest_checks_and_versions() {
    let src = TempDir::new("bk-man");
    std::fs::write(src.path().join("memories.json"), b"m").unwrap();
    let (bytes, _) = create(src.path(), &["memories"], "1.2.0", 0).unwrap();
    let (mut entries, man, _) = open(&bytes, "1.2.0").unwrap();
    // an extra entry that the manifest does not list
    entries.push(e("data/plugins/evil.dll", b"x"));
    assert!(check_manifest(&man, &entries).is_err());
    let mut m = man.clone();
    m.files
        .push(("plugins/evil.dll".into(), 1, "memories".into()));
    assert!(
        check_manifest(&m, &entries)
            .unwrap_err()
            .contains("may not")
    );
    let mut m = man.clone();
    m.format = 2;
    assert!(check_version(&m, "1.0").is_err());
    assert!(check_version(&man, "1.1.9").unwrap().is_some());
    assert!(check_version(&man, "1.10").unwrap().is_none());
    assert!(compare_versions("1.10.0", "1.9").is_gt());
    assert!(open(b"junk", "1").is_err());
}

#[test]
fn auto_backups() {
    assert_eq!(
        auto_backup_name(1_792_658_400),
        "rustyairsdr-auto-20261022-084000.onairbackup"
    );
    assert!(is_auto_backup_name(
        "rustyairsdr-auto-20261022-084000.onairbackup"
    ));
    assert!(!is_auto_backup_name("mine.onairbackup"));
    assert!(auto_backup_due(0, 5, 7));
    assert!(!auto_backup_due(100, 50, 1));
    assert!(auto_backup_due(1, 86_401, 1));
    let names: Vec<String> = (1..=5)
        .map(|d| auto_backup_name(d * 86_400))
        .chain(["mine.onairbackup".to_string()])
        .collect();
    let del = auto_backups_to_delete(&names, 2);
    assert_eq!(del.len(), 3);
    assert_eq!(del[0], auto_backup_name(86_400));
}
