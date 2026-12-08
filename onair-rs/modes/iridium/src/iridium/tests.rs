// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::synth::{GenConfig, IridiumGen, PAGER_TEXTS};
use super::*;
use onair_core::Generator;

fn run(cfg: GenConfig, secs: f64, block: usize) -> (Vec<Decode>, IridiumRx) {
    let mut g = IridiumGen::new(ID, RATE, cfg);
    let mut rx = IridiumRx::new();
    rx.set_tuning(DEFAULT_HZ, 0.0);
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * RATE) as usize;
    let mut buf = vec![C::default(); 65536];
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            decodes.append(&mut out.decodes);
        }
        done += n;
    }
    (decodes, rx)
}

fn kinds(d: &[Decode], k: &str) -> usize {
    d.iter().filter(|x| x.fields.iter().any(|(a, b)| a == "type" && b == k)).count()
}

#[test]
fn generator_decodes() {
    let (d, rx) = run(GenConfig::default(), 10.0, 65536);
    for x in &d {
        eprintln!("{}", x.summary);
    }
    eprintln!("{}", rx.status().text);
    assert!(kinds(&d, "IRA") >= 3, "ring alerts");
    assert!(d.iter().any(|x| x.position.is_some()));
    assert!(kinds(&d, "IBC") >= 1, "time");
    let pager: Vec<&Decode> = d.iter().filter(|x| x.summary.starts_with("Pager")).collect();
    assert!(pager.len() >= 3);
    assert!(pager.iter().any(|x| x.summary.contains(&PAGER_TEXTS[1][..60])));
    assert!(kinds(&d, "ACARS") >= 2, "acars");
    assert!(d.iter().any(|x| x.summary.starts_with("ACARS from") && x.position.is_some()));
    assert!(kinds(&d, "SafetyCast") >= 1, "safetycast");
    assert!(rx.status().locked);
}
