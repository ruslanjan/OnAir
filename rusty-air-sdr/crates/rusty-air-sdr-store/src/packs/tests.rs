// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::TempDir;

#[test]
fn sha256_known_answer() {
    let d = TempDir::new("sha");
    let p = d.path().join("abc");
    std::fs::write(&p, b"abc").unwrap();
    assert_eq!(
        sha256_file(&p).unwrap(),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
}

#[test]
fn catalog_tsv() {
    let text = "# comment\n\
                    p1\tPack one\tTest\tsrc\tCC0\tme\thttps://x/a\ta/a.txt\t5\tABC\n\
                    p1\tPack one\tTest\tsrc\tCC0\tme\tfile:///tmp/b\ta/b.txt\n\
                    bad\tshort\n\
                    p2\tt\tc\ts\tl\ta\thttp://insecure\tx.txt\n\
                    p3\tt\tc\ts\tl\ta\thttps://x\t../escape\n";
    let (v, errs) = parse_catalog_tsv(text);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].files.len(), 2);
    assert_eq!(v[0].files[0].sha256, "abc");
    assert_eq!(errs.len(), 3);
    assert!(
        builtin_catalog()
            .iter()
            .all(|p| p.files.iter().all(|f| safe_rel(&f.rel)))
    );
}

#[test]
fn fetch_verify_resume_remove() {
    let src = TempDir::new("pk-src");
    let data = TempDir::new("pk-data");
    let cache = TempDir::new("pk-cache");
    std::fs::write(src.path().join("a.txt"), b"alpha").unwrap();
    std::fs::write(src.path().join("b.txt"), b"beta!").unwrap();
    let url = |n: &str| format!("file://{}", src.path().join(n).display());
    let mut m = PackManager::new(data.path(), cache.path());
    let good = Pack {
        id: "p".into(),
        files: vec![
            PackFile {
                url: url("a.txt"),
                rel: "p/a.txt".into(),
                bytes: 5,
                ..Default::default()
            },
            PackFile {
                url: url("b.txt"),
                rel: "p/b.txt".into(),
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    let wrong = Pack {
        id: "w".into(),
        files: vec![PackFile {
            url: url("a.txt"),
            rel: "w/a.txt".into(),
            sha256: "00".into(),
            ..Default::default()
        }],
        root: Root::Cache,
        ..Default::default()
    };
    let net = Pack {
        id: "n".into(),
        files: vec![PackFile {
            url: "https://example.invalid/x".into(),
            rel: "n.txt".into(),
            ..Default::default()
        }],
        ..Default::default()
    };
    m.set_catalog(vec![good, wrong, net]);
    // network is off by default
    assert!(m.start("n").unwrap_err().contains("network"));
    assert!(m.start("zzz").is_err());

    m.start("p").unwrap();
    m.join();
    assert_eq!(m.state(), State::Done, "{}", m.error());
    assert_eq!(
        std::fs::read(data.path().join("p/b.txt")).unwrap(),
        b"beta!"
    );
    let inst = m.installed("p").unwrap();
    assert_eq!((inst.files, inst.bytes), (2, 10));
    assert_eq!(
        m.verify("p"),
        VerifyResult {
            checked: 2,
            ..Default::default()
        }
    );
    // a changed file is found; a new start fetches it again
    std::fs::write(data.path().join("p/a.txt"), b"ALPHA").unwrap();
    assert_eq!(m.verify("p").bad, 1);
    std::fs::remove_file(data.path().join("p/b.txt")).unwrap();
    assert_eq!(m.verify("p").missing, 1);
    m.start("p").unwrap();
    m.join();
    assert_eq!(m.state(), State::Done);
    assert_eq!(m.verify("p").missing, 0);
    // a pinned checksum that does not match
    m.start("w").unwrap();
    m.join();
    assert_eq!(m.state(), State::Failed);
    assert!(m.error().contains("SHA-256"));
    assert!(!cache.path().join("w/a.txt").exists());
    assert!(m.installed("w").is_none());
    assert!(m.remove("p"));
    assert!(!data.path().join("p/a.txt").exists());
    assert!(!m.remove("p"));
    assert_eq!(m.verify("p").detail, "not installed");
}
