// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator through receiver for every mode: clean and noisy signals, carrier and clock offsets, block sizes, bad input.

use crate::rx::{MeshReceiver, ModeCfg};
use crate::testsig::{GenOpts, MeshGen};
use crate::*;
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput, TableOut};

pub(crate) fn run(
    cfg: ModeCfg,
    opts: GenOpts,
    secs: f64,
    block: usize,
) -> (Vec<Decode>, Vec<TableOut>) {
    let mut g = MeshGen::new(cfg, opts);
    let mut rx = MeshReceiver::new(cfg);
    let total = (secs * cfg.rate) as usize;
    let mut buf = vec![Complex32::default(); 8192];
    let mut out = RxOutput::default();
    let (mut decs, mut tabs) = (Vec::new(), Vec::new());
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            decs.append(&mut out.decodes);
            tabs.append(&mut out.tables);
        }
        done += n;
    }
    (decs, tabs)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

fn opts(snr_db: f64) -> GenOpts {
    GenOpts {
        snr_db,
        ..GenOpts::default()
    }
}

fn has(d: &[Decode], text: &str) -> bool {
    d.iter().any(|x| x.summary.contains(text))
}

#[test]
fn meshtastic_scene_at_0_db() {
    let (d, t) = run(MESHTASTIC, opts(0.0), 6.0, 4096);
    assert!(d.len() >= 7, "{} decodes", d.len());
    assert!(has(&d, "Good morning mesh, base is up"));
    assert!(has(&d, "Hill relay hears you 5/5"));
    assert!(has(&d, "Vilnius Base (VB1)"));
    let pos = d
        .iter()
        .find(|x| x.summary.starts_with("POSITION_APP"))
        .expect("position");
    let (la, lo) = pos.position.expect("at");
    assert!((la - 54.695).abs() < 1e-4 && (lo - 25.265).abs() < 1e-4);
    assert!(d.iter().all(|x| field(x, "channel") == Some("LongFast")));
    let nodes = t
        .iter()
        .rev()
        .find(|x| x.key == "meshtastic_nodes")
        .expect("node table");
    assert_eq!(nodes.rows.len(), 3);
    assert!(
        nodes
            .rows
            .iter()
            .any(|r| r[1] == "Neris Walker" && !r[5].is_empty())
    );
    let msgs = t
        .iter()
        .rev()
        .find(|x| x.key == "meshtastic_messages")
        .expect("message table");
    assert_eq!(msgs.rows.len(), 2);
}

#[test]
fn meshtastic_weak_offset_and_clock() {
    // -15 dB in the LoRa band, 9 kHz off, the transmitter's clock 40 ppm slow
    let (d, _) = run(
        MESHTASTIC,
        GenOpts {
            snr_db: -15.0,
            cfo_hz: 9000.0,
            ppm: 40.0,
            ..GenOpts::default()
        },
        2.6,
        4096,
    );
    assert!(d.len() >= 3, "{} decodes", d.len());
    let cfo: f64 = field(&d[0], "carrier offset Hz").unwrap().parse().unwrap();
    assert!((cfo - 9000.0).abs() < 1600.0, "cfo {cfo}");
}

#[test]
fn meshcore_scene_and_offsets() {
    let (d, t) = run(
        MESHCORE,
        GenOpts {
            snr_db: -5.0,
            cfo_hz: -2000.0,
            ppm: -25.0,
            ..GenOpts::default()
        },
        5.5,
        4096,
    );
    assert_eq!(
        d.len(),
        4,
        "{:?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>()
    );
    assert!(has(&d, "Old Town Companion, Chat") && has(&d, "signature ok"));
    assert!(has(&d, "Hello from the old town"));
    assert!(has(&d, "Repeater on the tower works well, 1 hop"));
    assert!(d.iter().filter(|x| x.position.is_some()).count() == 2);
    let nodes = t
        .iter()
        .rev()
        .find(|x| x.key == "meshcore_nodes")
        .expect("node table");
    assert!(
        nodes
            .rows
            .iter()
            .any(|r| r[1] == "TV Tower Repeater" && r[4] == "Repeater")
    );
}

#[test]
fn lora_aprs_at_minus_15_db() {
    let (d, _) = run(LORA_APRS, opts(-15.0), 12.0, 4096);
    assert_eq!(d.len(), 4);
    let p = d[0].position.expect("position");
    assert!((p.0 - 54.6872).abs() < 1e-3 && (p.1 - 25.2797).abs() < 1e-3);
    assert!(has(&d, "Meet at the tower at 9") && has(&d, "Vilnius iGate online"));
}

#[test]
fn meshcom_at_minus_10_db() {
    let (d, t) = run(
        MESHCOM,
        GenOpts {
            snr_db: -10.0,
            cfo_hz: 3000.0,
            ppm: 20.0,
            ..GenOpts::default()
        },
        4.0,
        4096,
    );
    assert!(d.len() >= 3, "{} decodes", d.len());
    assert!(d[0].position.is_some() && has(&d, "battery 85 %"));
    assert!(has(&d, "Hello MeshCom from Vilnius") && has(&d, "Group 246 check-in"));
    let msgs = t
        .iter()
        .rev()
        .find(|x| x.key == "meshcom_messages")
        .expect("message table");
    assert_eq!(msgs.rows.len(), 2);
}

#[test]
fn lorawan_three_channels_all_sf() {
    let (d, t) = run(LORAWAN, opts(-5.0), 5.0, 4096);
    assert!(d.len() >= 5, "{} decodes", d.len());
    for sf in ["7", "8", "9", "10", "12"] {
        assert!(d.iter().any(|x| field(x, "SF") == Some(sf)), "SF{sf}");
    }
    for f in [868.1, 868.3, 868.5] {
        let near = |x: &Decode| {
            field(x, "frequency MHz")
                .and_then(|v| v.parse::<f64>().ok())
                .is_some_and(|v| (v - f).abs() < 0.005)
        };
        assert!(d.iter().any(near), "{f}");
    }
    assert!(has(&d, "Dragino") && has(&d, "DevStatusAns"));
    let nodes = t
        .iter()
        .rev()
        .find(|x| x.key == "lorawan_nodes")
        .expect("device table");
    assert!(nodes.rows.iter().any(|r| r[1].contains("Things")));
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let sums = |b| {
        run(LORAWAN, opts(0.0), 1.6, b)
            .0
            .into_iter()
            .map(|x| (x.summary, x.fields))
            .collect::<Vec<_>>()
    };
    let a = sums(4096);
    assert!(a.len() >= 3);
    assert_eq!(a, sums(37));
    assert_eq!(a, sums(1));
}

#[test]
fn wide_lora_2_4_ghz() {
    // Meshtastic LORA_24: LongFast at 812.5 kHz
    let s = presets::meshtastic_setting("LORA_24", "LongFast").unwrap();
    let mut rx = MeshReceiver::new(MESHTASTIC);
    rx.set_param("region", "LORA_24").unwrap();
    rx.set_tuning(s.freq_hz, 0.0);
    let p = phy::Params {
        sf: s.sf,
        bw_hz: s.bw_hz,
        cr: s.cr,
        preamble: 16,
        sync_word: 0x2B,
        ldro: s.ldro,
        ..phy::Params::default()
    };
    let n = proto::mt_user(&proto::MtNode {
        num: 7,
        long_name: "Wide",
        short_name: "W",
        hw: 0,
        lat: 0.0,
        lon: 0.0,
        alt: 0.0,
    });
    let pk = proto::meshtastic_packet(
        7,
        u32::MAX,
        5,
        3,
        3,
        "LongFast",
        &rusty_air_sdr_mesh::tables::DEFAULT_PSK,
        &proto::meshtastic_data(4, &n, 0),
    );
    let f = phy::TxFrame {
        data: phy::encode(&p, &pk),
        p,
        start_sec: 0.01,
        freq_hz: 20e3,
        sro_ppm: 0.0,
        amp: 0.3,
        phase0: 0.0,
    };
    let mut x = vec![Complex32::default(); ((f.end_sec() + 0.02) * MESHTASTIC.rate) as usize];
    f.render(&mut x, 0.0, MESHTASTIC.rate);
    let mut out = RxOutput::default();
    rx.process(&x, &mut out);
    assert_eq!(out.decodes.len(), 1);
    assert!(out.decodes[0].summary.contains("Wide (W)"));
}

#[test]
fn hashtag_directory() {
    let name = crate::directory::DIRECTORY[3].1;
    let pk = proto::meshcore_group_text(
        &proto::hashtag_secret(name),
        "Tagger",
        1,
        "from the directory",
        &[],
    );
    let mut k = proto::Keys::new();
    assert!(!k.decode_meshcore(&pk).decrypted);
    for (_, n) in crate::directory::DIRECTORY {
        k.add_meshcore(n, "");
    }
    let r = k.decode_meshcore(&pk);
    assert_eq!(r.channel, name);
    assert_eq!(r.messages[0].text, "from the directory");
    let mut rx = MeshReceiver::new(MESHCORE);
    assert!(rx.set_param("directory", "true").is_ok());
    assert!(
        rx.set_param("channels", "#mytag; Club=00112233445566778899aabbccddeeff")
            .is_ok()
    );
    assert!(rx.set_param("channels", "Bad=xyz!").is_err());
}

#[test]
fn params_and_bad_input() {
    for d in MODES {
        let mut rx = (d.receiver)();
        for p in rx.params() {
            assert!(
                rx.set_param(&p.key, &p.value).is_ok(),
                "{} {}",
                d.info.id,
                p.key
            );
        }
        assert!(rx.set_param("no_such", "1").is_err());
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(
            &vec![Complex32::new(f32::NAN, f32::INFINITY); 9000],
            &mut out,
        );
        let mut big = vec![Complex32::new(1e30, -1e30); 9000];
        big[5] = Complex32::new(f32::NEG_INFINITY, 0.0);
        rx.process(&big, &mut out);
        // white noise: no decodes
        let mut g = MeshGen::new(
            rx::ModeCfg {
                proto: presets::Proto::Lorawan,
                ..LORAWAN
            },
            opts(-60.0),
        );
        let mut x = vec![Complex32::default(); (0.3 * d.info.sample_rate) as usize];
        g.generate(&mut x);
        rx.process(&x, &mut out);
        assert!(out.decodes.is_empty(), "{}", d.info.id);
        let _ = rx.status();
        rx.reset();
        rx.set_tuning(f64::NAN, 0.0);
        rx.set_tuning(100e6, 0.0);
        rx.process(&x[..1000], &mut out);
    }
    let mut rx = MeshReceiver::new(MESHTASTIC);
    assert!(rx.set_param("region", "MARS").is_err());
    assert!(rx.set_param("preset", "ShortTurbo").is_ok());
    assert!(rx.set_param("all_presets", "true").is_ok());
    assert!(
        rx.set_param("channels", "Secret=BwcHBwcHBwcHBwcHBwcHBw==")
            .is_ok()
    );
}
