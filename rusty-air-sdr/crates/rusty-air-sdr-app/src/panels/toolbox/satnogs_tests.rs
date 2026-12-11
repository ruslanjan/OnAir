// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the SatNOGS transmitters window (no network: the lists are files or a test source).

use super::satnogs::*;
use super::tests::{draw, temp_dir, with_cx};
use rusty_air_sdr_core::{ModeId, Station};
use rusty_air_sdr_geo::satnogs_fetch::{SAT_URL, TX_URL};

const TXS: &str = r#"[
    {"uuid":"a","description":"Mode V/U FM","alive":true,"status":"active","mode":"FM","norad_cat_id":25544,"downlink_low":437800000},
    {"uuid":"b","description":"APRS","alive":true,"status":"active","mode":"AFSK1k2","norad_cat_id":25544,"downlink_low":145825000,"baud":1200},
    {"uuid":"c","description":"SSTV","alive":true,"status":"active","mode":"SSTV","norad_cat_id":25544,"downlink_low":145800000}
]"#;
const ISS: &str = "ISS (ZARYA)\n1 25544U 98067A   20194.88612269 -.00002218  00000-0 -31515-4 0  9992\n2 25544  51.6461 221.2784 0001413  89.1723 280.4612 15.49507896236008\n";

#[test]
fn import_filter_tune_and_next_pass() {
    let dir = temp_dir("satnogs");
    let src = dir.join("dl");
    std::fs::create_dir_all(&src).unwrap();
    std::fs::write(src.join("tx.json"), TXS).unwrap();
    std::fs::write(src.join("sats.json"), r#"[{"norad_cat_id":25544,"name":"ISS"}]"#).unwrap();
    std::fs::write(src.join("iss.txt"), ISS).unwrap();
    std::fs::write(src.join("bad.json"), "{}").unwrap();
    let mut p = SatnogsPanel::new(dir.clone());
    p.import(&src.join("bad.json"), "transmitters.json");
    assert!(p.note.contains("is not a SatNOGS list"));
    p.import(&src.join("tx.json"), "transmitters.json");
    p.import(&src.join("sats.json"), "satellites.json");
    p.import(&src.join("iss.txt"), "elements.txt");
    assert_eq!(p.all.len(), 3);
    assert!(p.all.iter().all(|t| t.sat_name == "ISS"));
    // Kept in the data folder for the next run.
    let mut q = SatnogsPanel::new(dir.clone());
    q.load_cache();
    assert_eq!(q.all.len(), 3);
    // The next pass, at the epoch of the elements, for a station in Vilnius.
    let epoch = 1_594_588_550.0;
    let n = p.next_pass(25544, Some((54.7, 25.3)), 100.0, epoch).expect("a pass in a day");
    assert!(n.aos >= epoch && n.aos < epoch + 86400.0 && n.max_el >= 5.0, "{n:?}");
    assert_eq!(p.next_pass(25544, None, 0.0, epoch), None);
    let st = Station::default();
    let aprs = p.all.iter().find(|t| t.uuid == "b").unwrap().clone();
    let (_, r) = with_cx(&[], &st, 100e6, |cx| SatnogsPanel::tune(&aprs, cx));
    assert_eq!((r.mode, r.center, r.offset), (Some(ModeId("aprs")), Some(145.825e6), Some(0.0)));
    let sstv = p.all.iter().find(|t| t.uuid == "c").unwrap().clone();
    let (_, r) = with_cx(&[], &st, 100e6, |cx| SatnogsPanel::tune(&sstv, cx));
    assert_eq!((r.mode, r.center), (None, Some(145.8e6)));
    p.f.text = "aprs".into();
    draw(&mut p, &st);
    let _ = std::fs::remove_dir_all(dir);
}

fn fake_get(url: &str) -> Result<Vec<u8>, String> {
    Ok(if url == SAT_URL { r#"[{"norad_cat_id":25544,"name":"ISS"}]"# } else { TXS }.as_bytes().to_vec())
}

fn no_net(_: &str) -> Result<Vec<u8>, String> {
    Err("no network".into())
}

fn wait(p: &mut SatnogsPanel) {
    for _ in 0..500 {
        if !p.poll_refresh() {
            return;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    panic!("the refresh did not end");
}

#[test]
fn refresh_downloads_and_a_failure_keeps_the_lists() {
    let dir = temp_dir("satnogs_refresh");
    let mut p = SatnogsPanel::new(dir.clone());
    p.load_cache();
    assert_eq!((p.all.len(), p.fetched_at), (0, 0.0));
    p.start_refresh(fake_get);
    assert_eq!(p.note, "Downloading...");
    wait(&mut p);
    assert_eq!((p.all.len(), p.note.as_str()), (3, "3 transmitters"));
    assert!(p.fetched_at > 0.0);
    p.start_refresh(no_net);
    wait(&mut p);
    assert_eq!(p.note, "Download failed: could not download the satellite list: no network");
    assert_eq!(p.all.len(), 3);
    draw(&mut p, &Station::default());
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn the_mapped_modes_exist() {
    for m in ["AFSK1k2", "GMSK9k6", "LRPT", "APT", "FM", "CW"] {
        let id = rusty_air_sdr_geo::satnogs::mode_for(m).unwrap();
        assert!(rusty_air_sdr_modes::registry::info(ModeId(id)).is_some(), "{id}");
    }
    assert!(TX_URL.starts_with("https://db.satnogs.org/") && SAT_URL.starts_with("https://db.satnogs.org/"));
}
