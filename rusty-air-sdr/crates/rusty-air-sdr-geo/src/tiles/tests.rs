// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::net::TcpListener;

fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rusty-air-sdr-geo-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

#[test]
fn tile_maths() {
    assert_eq!(tile_of(0.0, 0.0, 0), TileKey { z: 0, x: 0, y: 0 });
    assert_eq!(
        tile_of(54.687, 25.28, 10),
        TileKey {
            z: 10,
            x: 583,
            y: 325
        }
    );
    // 180 E is 180 W
    assert_eq!(tile_of(90.0, 180.0, 3), TileKey { z: 3, x: 0, y: 0 });
    assert_eq!(tile_of(90.0, 179.9, 3), TileKey { z: 3, x: 7, y: 0 });
    assert_eq!(tile_of(-90.0, -180.0, 3), TileKey { z: 3, x: 0, y: 7 });
    let (x, y) = world_xy(54.687, 25.28, 12);
    let (la, lo) = world_to_latlon(x, y, 12);
    assert!((la - 54.687).abs() < 1e-9 && (lo - 25.28).abs() < 1e-9);
    let k = TileKey {
        z: 12,
        x: 2334,
        y: 1290,
    };
    assert_eq!(k.rel_path(), "12/2334/1290.png");
    assert_eq!(TileKey::parse_path("/12/2334/1290.png"), Some(k));
    assert_eq!(TileKey::parse_path("12\\2334\\1290.png"), Some(k));
    for bad in [
        "1/2/0.png",
        "12/2334/1290.jpg",
        "x/1/1.png",
        "20/0/0.png",
        "1/0/0/0.png",
    ] {
        assert_eq!(TileKey::parse_path(bad), None, "{bad}");
    }
}

#[test]
fn area_plans() {
    let p = plan_area(54.6, 25.2, 54.8, 25.4, 0, 12, MAX_DOWNLOAD_TILES);
    assert!(!p.too_many && p.tiles.len() as u64 == p.count && p.count > 13);
    assert_eq!(p.est_bytes, p.count * AVG_TILE_BYTES);
    let w = plan_area(-80.0, -180.0, 80.0, 180.0, 0, 19, MAX_DOWNLOAD_TILES);
    assert!(w.too_many && w.tiles.is_empty());
    // across the date line: both sides
    let d = plan_area(-10.0, 170.0, 10.0, -170.0, 4, 4, 1000);
    assert!(d.tiles.iter().any(|t| t.x == 0) && d.tiles.iter().any(|t| t.x == 15));
}

#[test]
fn png_round_trip_and_cap() {
    let px: Vec<u8> = (0..256 * 256).flat_map(|i| [i as u8, 2, 3, 255]).collect();
    let png = encode_png(256, 256, &px);
    let (w, h, back) = decode_png(&png).unwrap();
    assert_eq!((w, h), (256, 256));
    assert_eq!(back, px);
    assert!(decode_png(b"not a png").is_none());
    assert!(decode_png(&[]).is_none());
    let d = tmp("cap");
    for i in 0..10u32 {
        let p = d.join(TileKey { z: 5, x: i, y: 1 }.rel_path());
        write_atomic(&p, &vec![0u8; 1000]).unwrap();
        let f = std::fs::File::options().write(true).open(&p).unwrap();
        f.set_modified(std::time::UNIX_EPOCH + Duration::from_secs(1_000_000 + u64::from(i)))
            .unwrap();
    }
    assert_eq!(
        cache_usage(&d),
        CacheUsage {
            files: 10,
            bytes: 10_000
        }
    );
    assert_eq!(enforce_cap(&d, 4500), 6);
    assert_eq!(cache_usage(&d).files, 4);
    // the oldest went first
    assert!(!d.join("5/0/1.png").exists() && d.join("5/9/1.png").exists());
    let _ = std::fs::remove_dir_all(&d);
}

fn wait(s: &TileService, n: usize) -> Vec<TileResult> {
    let mut v = Vec::new();
    for _ in 0..500 {
        v.extend(s.poll());
        if v.len() >= n {
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    v
}

#[test]
fn service_reads_the_cache_and_downloads_only_when_allowed() {
    // a loopback tile server that counts its requests
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let hits = Arc::new(AtomicU64::new(0));
    let h2 = hits.clone();
    let body = encode_png(4, 4, &[10u8; 64]);
    std::thread::spawn(move || {
        for s in l.incoming().flatten() {
            let mut s = s;
            let mut buf = [0u8; 2048];
            let n = s.read(&mut buf).unwrap_or(0);
            let req = String::from_utf8_lossy(&buf[..n]).to_string();
            h2.fetch_add(1, Ordering::Relaxed);
            assert!(req.contains("RustyAirSDR/"), "User-Agent: {req}");
            let (code, b): (&str, &[u8]) = if req.starts_with("GET /3/") {
                ("200 OK", &body)
            } else {
                ("404 Not Found", b"no")
            };
            let _ = write!(
                s,
                "HTTP/1.1 {code}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                b.len()
            );
            let _ = s.write_all(b);
        }
    });
    let d = tmp("svc");
    let mut c = TileConfig::new(d.clone());
    c.source.url = format!("http://127.0.0.1:{port}/{{z}}/{{x}}/{{y}}.png");
    c.source.id = "test".into();
    // a tile already in the cache
    write_atomic(&c.dir().join("2/1/1.png"), &encode_png(2, 2, &[7u8; 16])).unwrap();
    let s = TileService::start(c.clone(), false);
    assert!(s.request(TileKey { z: 2, x: 1, y: 1 }));
    assert!(s.request(TileKey { z: 3, x: 1, y: 1 }));
    let r = wait(&s, 2);
    assert!(matches!(&r[0], TileResult::Ready(t) if t.width == 2));
    assert_eq!(r[1], TileResult::Missing(TileKey { z: 3, x: 1, y: 1 }));
    assert_eq!(
        hits.load(Ordering::Relaxed),
        0,
        "no network while downloads are off"
    );
    s.set_download(true);
    assert!(s.request(TileKey { z: 3, x: 1, y: 1 }));
    assert!(s.request(TileKey { z: 4, x: 1, y: 1 }));
    let r = wait(&s, 2);
    assert!(matches!(&r[0], TileResult::Ready(t) if t.width == 4));
    assert!(matches!(&r[1], TileResult::Failed(_, e) if e.contains("404")));
    assert!(c.dir().join("3/1/1.png").exists());
    assert_eq!(s.stats.downloaded.load(Ordering::Relaxed), 1);
    // now from the cache: no new request to the server
    let before = hits.load(Ordering::Relaxed);
    assert!(s.request(TileKey { z: 3, x: 1, y: 1 }));
    assert!(matches!(&wait(&s, 1)[0], TileResult::Ready(_)));
    assert_eq!(hits.load(Ordering::Relaxed), before);
    drop(s);
    let _ = std::fs::remove_dir_all(&d);
}
