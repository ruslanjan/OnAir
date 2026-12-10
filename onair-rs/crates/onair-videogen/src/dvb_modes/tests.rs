// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Known answers from `tests/tv/test_dvb_modes.cpp` of the C++ app (the workbook DVB_transmission_modes.xlsx).
// The figures are those of the workbook, with all their digits.
#![allow(clippy::excessive_precision)]
use super::*;

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

fn find(s: DvbSystem, name: &str) -> Option<&'static DvbMode> {
    dvb_modes(s).iter().find(|m| mode_name(m) == name)
}

fn expect(s: DvbSystem, name: &str, bw: f64, rate: f64, cn: f64) {
    let m = find(s, name).unwrap_or_else(|| panic!("no mode {name}"));
    assert!(near(m.bw_mhz, bw), "{name}: bandwidth {}", m.bw_mhz);
    assert!(near(m.rate_mbps, rate), "{name}: bitrate {}", m.rate_mbps);
    assert!(m.has_cn && near(m.cn_db, cn), "{name}: C/N {}", m.cn_db);
}

fn link(kbps: f64, bw_mhz: f64, cn_db: f64) -> LinkInput {
    LinkInput {
        kbps,
        bw_mhz,
        cn_db,
    }
}

#[test]
fn counts() {
    let want = [480, 35600, 7120, 5, 312, 714];
    for s in SYSTEMS {
        assert_eq!(dvb_modes(s).len(), want[s.index()], "{}", s.name());
        assert!(!mode_params(s).is_empty());
    }
    let no_cn = dvb_modes(DvbSystem::S2)
        .iter()
        .filter(|m| !m.has_cn)
        .count();
    assert_eq!(no_cn, 24 * 2 * 3);
}

#[test]
fn values() {
    expect(
        DvbSystem::T,
        "T-8MHz-2K-GI1/4-QPSK-1/2",
        7.6116071428571432,
        4.9764705882352942,
        3.5,
    );
    expect(
        DvbSystem::T,
        "T-8MHz-8K-GI1/4-64-QAM-2/3",
        7.608258929,
        19.905882353,
        16.7,
    );
    expect(
        DvbSystem::T2,
        "T2-5MHz-1K-GI1/16-PP4-QPSK-1/2-N",
        4.7600446428571432,
        4.1872393401805166,
        1.42,
    );
    expect(
        DvbSystem::T2Narrow,
        "T2-1.7MHz-1K-GI1/16-PP4-QPSK-1/2-N",
        1.536958076584507,
        1.3520065052625116,
        1.42,
    );
    expect(
        DvbSystem::T2,
        "T2-8MHz-32KE-GI1/128-PP7-256-QAM-3/5-N",
        7.768136161,
        36.162504683,
        16.43,
    );
    expect(
        DvbSystem::S,
        "S-QPSK-1/2",
        1.35,
        0.92156862745098034,
        4.145276818377809,
    );
    expect(
        DvbSystem::S2,
        "S2-QPSK-1/4-N-POff-RO0.20",
        1.2,
        0.49024315173899663,
        -2.35,
    );
    expect(
        DvbSystem::S2X,
        "S2X-QPSK 13/45-N-POff-RO0.20",
        1.2,
        0.56780547860880271,
        -2.03,
    );
    expect(
        DvbSystem::S2X,
        "S2X-BPSK-S 1/5-VL1-RO0.05",
        1.05,
        0.073072532,
        -9.9,
    );
    let sf = find(DvbSystem::S2, "S2-16APSK-3/4-S-POn-RO0.35").unwrap();
    assert!(!sf.has_cn && near(sf.rate_mbps, 2.761633428));
}

#[test]
fn fit() {
    let t = find(DvbSystem::T, "T-8MHz-8K-GI1/4-64-QAM-2/3").unwrap();
    let f = fit_mode(t, &link(19000.0, 8.0, 20.0));
    assert!(f.ok && near(f.margin_db, 3.3) && near(f.bw_mhz, t.bw_mhz) && f.symbol_rate == 0.0);
    assert!(!fit_mode(t, &link(20000.0, 8.0, 20.0)).ok);
    assert!(!fit_mode(t, &link(19000.0, 7.5, 20.0)).ok);
    assert!(!fit_mode(t, &link(19000.0, 8.0, 16.6)).ok);
    assert!(fit_mode(t, &link(19000.0, 8.0, 16.7)).ok);

    let s = find(DvbSystem::S2, "S2-QPSK-1/4-N-POff-RO0.20").unwrap();
    let f = fit_mode(s, &link(1000.0, 3.0, 0.0));
    assert!(f.ok && near(f.symbol_rate, 1.0 / s.rate_mbps) && near(f.bw_mhz, 1.2 / s.rate_mbps));
    assert!(near(f.capacity_mbps, 3.0 / 1.2 * s.rate_mbps));
    assert!(!fit_mode(s, &link(1000.0, 2.4, 0.0)).ok);
    assert!(fit_mode(s, &link(1000.0, f.bw_mhz, 0.0)).ok);
    assert!(!fit_mode(s, &link(1000.0, 3.0, -2.4)).ok);
    let sh = find(DvbSystem::S2, "S2-QPSK-1/4-S-POff-RO0.20").unwrap();
    assert!(!fit_mode(sh, &link(100.0, 10.0, 30.0)).ok);
}

#[test]
fn available() {
    let l = link(19000.0, 8.0, 20.0);
    let t = available_modes(DvbSystem::T, &open_filter(), &l);
    assert_eq!(mode_name(t[0].mode), "T-6MHz-8K-GI1/32-64-QAM-3/4");
    for w in t.windows(2) {
        assert!(!better_choice(&w[1], &w[0]), "not sorted best first");
    }
    for c in &t {
        assert!(c.fit.ok && c.fit.capacity_mbps >= 19.0 && c.fit.margin_db >= 0.0);
    }
    let mut qpsk = open_filter();
    qpsk[3] = 0;
    assert!(available_modes(DvbSystem::T, &qpsk, &l).is_empty());
    assert_eq!(why_none(DvbSystem::T, &qpsk, &l), NoMode::NoCapacity);
    let q5 = available_modes(DvbSystem::T, &qpsk, &link(5000.0, 8.0, 20.0));
    assert!(!q5.is_empty() && q5.iter().all(|c| c.mode.value[3] == 0));
    let low = link(1000.0, 8.0, 3.0);
    assert!(available_modes(DvbSystem::T, &open_filter(), &low).is_empty());
    assert_eq!(
        why_none(DvbSystem::T, &open_filter(), &low),
        NoMode::CnTooLow(3.5)
    );

    let s2 = available_modes(DvbSystem::S2, &open_filter(), &link(2000.0, 3.0, 6.0));
    assert_eq!(mode_name(s2[0].mode), "S2-8PSK-3/5-N-POff-RO0.20");
    assert!(available_modes(DvbSystem::T2, &open_filter(), &link(1000.0, 2.0, 30.0)).is_empty());
    let nb = available_modes(
        DvbSystem::T2Narrow,
        &open_filter(),
        &link(1000.0, 2.0, 30.0),
    );
    assert!(!nb.is_empty() && nb[0].fit.bw_mhz < 1.6);
    assert!(
        !dvb_modes(DvbSystem::T2)
            .iter()
            .any(|m| mode_name(m).starts_with("T2-1.7MHz"))
    );
}

#[test]
fn t2_lite() {
    let (mut lite, mut base) = (0, 0);
    for sys in [DvbSystem::T2, DvbSystem::T2Narrow] {
        for m in dvb_modes(sys) {
            let (fft, pp, modu, cr, fr) =
                (m.value[1], m.value[4], m.value[5], m.value[6], m.value[7]);
            if m.value[T2_PROFILE_PARAM] == 0 {
                base += 1;
                assert!(cr < 6 && m.cap_mbps == 0.0);
                continue;
            }
            lite += 1;
            assert!(mode_name(m).ends_with("-Lite"));
            assert!((1..=4).contains(&fft) && pp != 7 && fr == 1 && cr != 4 && cr != 5);
            assert!(!(modu == 3 && (cr == 2 || cr == 3)));
            assert!(near(m.cap_mbps, 4.0) && m.has_cn == (cr < 6));
        }
    }
    assert_eq!((lite, base), (7040 + 1408, 28560 + 5712));
    assert!(find(DvbSystem::T2, "T2-8MHz-16K-GI1/32-PP4-QPSK-1/2-S").is_some());
    assert!(find(DvbSystem::T2, "T2-8MHz-16K-GI1/32-PP4-QPSK-1/2-S-Lite").is_none());
    assert!(find(DvbSystem::T2, "T2-8MHz-16K-GI1/16-PP2-QPSK-1/2-S").is_some());
    assert!(find(DvbSystem::T2, "T2-8MHz-16K-GI1/16-PP2-QPSK-1/2-S-Lite").is_none());

    let a = find(
        DvbSystem::T2Narrow,
        "T2-1.7MHz-8K-GI1/4-PP1-QPSK-1/3-S-Lite",
    )
    .unwrap();
    assert!(
        near(a.rate_mbps, 0.7114682663884542) && near(a.bw_mhz, 1.5353814783230633) && !a.has_cn
    );
    let fa = fit_mode(a, &link(700.0, 2.0, 99.0));
    assert!(near(fa.capacity_mbps, 0.7114682663884542) && !fa.ok);
    let b = find(DvbSystem::T2, "T2-8MHz-16K-GI1/32-PP7-64-QAM-2/5-S-Lite").unwrap();
    assert!(near(b.rate_mbps, 16.756556036556038) && near(b.bw_mhz, 7.607700892857143));
    assert!(near(
        fit_mode(b, &link(3000.0, 8.0, 99.0)).capacity_mbps,
        4.0
    ));

    let mut f = open_filter();
    f[T2_PROFILE_PARAM] = 1;
    assert!(available_modes(DvbSystem::T2, &f, &link(5000.0, 8.0, 30.0)).is_empty());
    assert_eq!(
        why_none(DvbSystem::T2, &f, &link(5000.0, 8.0, 30.0)),
        NoMode::LiteCap
    );
    let mut k32 = f;
    k32[1] = 5;
    assert_eq!(
        why_none(DvbSystem::T2, &k32, &link(1000.0, 8.0, 30.0)),
        NoMode::LiteRules
    );
    assert!(NoMode::CnTooLow(3.5).text().contains("3.5 dB"));
    let lite3 = available_modes(DvbSystem::T2, &f, &link(3000.0, 8.0, 20.0));
    assert!(!lite3.is_empty());
    assert!(
        lite3
            .iter()
            .all(|c| c.mode.value[T2_PROFILE_PARAM] == 1 && c.fit.capacity_mbps <= 4.0 + 1e-9)
    );
    f[T2_PROFILE_PARAM] = 0;
    assert!(
        available_modes(DvbSystem::T2, &f, &link(3000.0, 8.0, 20.0))
            .iter()
            .all(|c| c.mode.value[T2_PROFILE_PARAM] == 0)
    );
    assert!(
        available_modes(DvbSystem::T2, &open_filter(), &link(3000.0, 8.0, 20.0))
            .iter()
            .any(|c| c.mode.value[T2_PROFILE_PARAM] == 1)
    );
    f[T2_PROFILE_PARAM] = -1;
    f[6] = 6; // 1/3: only T2-Lite modes, none of which has a C/N
    let n13: Vec<_> = dvb_modes(DvbSystem::T2)
        .iter()
        .filter(|m| matches(m, &f))
        .collect();
    assert!(!n13.is_empty() && n13.iter().all(|m| m.value[T2_PROFILE_PARAM] == 1));
    assert!(available_modes(DvbSystem::T2, &f, &link(1000.0, 8.0, 40.0)).is_empty());
    assert_eq!(
        why_none(DvbSystem::T2, &f, &link(1000.0, 8.0, 40.0)),
        NoMode::NoCnFigure
    );
}

#[test]
fn filter_texts() {
    let mut old = open_filter();
    filter_from_text(DvbSystem::T2, "4,3,0,6,1,0,0,1", &mut old);
    assert_eq!(old, [4, 3, 0, 6, 1, 0, 0, 1, -1]);
    old[T2_PROFILE_PARAM] = 1;
    let txt = filter_text(DvbSystem::T2, &old);
    let mut back = open_filter();
    filter_from_text(DvbSystem::T2, &txt, &mut back);
    assert_eq!(txt, "4,3,0,6,1,0,0,1,1");
    assert_eq!(back, old);
    let mut bad = open_filter();
    filter_from_text(DvbSystem::T2, "99,-5,x,0", &mut bad);
    assert!(bad[0] == -1 && bad[1] == -1 && bad[3] == 0 && bad[T2_PROFILE_PARAM] == -1);
    let mut s2 = open_filter();
    filter_from_text(DvbSystem::S2, "1,2,0,1,2", &mut s2);
    assert_eq!(filter_text(DvbSystem::S2, &s2), "1,2,0,1,2");
}
