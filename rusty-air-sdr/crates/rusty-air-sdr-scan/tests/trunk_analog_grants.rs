// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The control channel receivers of the analog trunked systems (MPT 1327, Motorola Type II, EDACS, LTR) on their test
//! signals: the trunking follower must read voice grants from what they decode, with the talkgroup and the voice channel.

use rusty_air_sdr_core::{Complex32, Decode, ModeId, RxOutput};
use rusty_air_sdr_scan::trunkfollow::{grants_from_decode, voice_mode};
use rusty_air_sdr_scan::trunkpool::{ChannelPlan, GrantEvent, Proto};

/// Run a mode's receiver on `secs` of its test signal; the grants the follower reads from its decodes.
fn grants(mode: &'static str, secs: f64, plan: &ChannelPlan) -> (Vec<GrantEvent>, Vec<Decode>) {
    let id = ModeId(mode);
    let info = rusty_air_sdr_modes::registry::info(id).expect("mode");
    let mut generator = rusty_air_sdr_modes::registry::generator(id).expect("test signal");
    let mut rx = rusty_air_sdr_modes::registry::receiver(id).expect("receiver");
    let mut buf = vec![Complex32::new(0.0, 0.0); 4096];
    let mut decodes = Vec::new();
    let mut left = (secs * info.sample_rate) as usize;
    while left > 0 {
        let n = left.min(buf.len());
        generator.generate(&mut buf[..n]);
        let mut out = RxOutput::default();
        rx.process(&buf[..n], &mut out);
        decodes.extend(out.decodes);
        left -= n;
    }
    let g = decodes
        .iter()
        .flat_map(|d| grants_from_decode(d, plan))
        .collect();
    (g, decodes)
}

fn has(g: &[GrantEvent], f: impl Fn(&GrantEvent) -> bool) -> bool {
    g.iter().any(f)
}

#[test]
fn mpt1327_speech_gtc_is_a_grant() {
    let mut plan = ChannelPlan::default();
    plan.set_channel(17, 169.2125e6);
    let (g, d) = grants("mpt1327_trunking", 6.0, &plan);
    // GTC 5/1234 to channel 17 for speech, from ident 2003; the GTC to channel 1023 is for data
    assert!(
        has(&g, |g| g.proto == Proto::Mpt1327
            && g.tg == 51_234
            && g.src == 2003
            && g.channel == 17
            && g.freq_hz == 169.2125e6),
        "{g:?}\n{d:?}"
    );
    assert!(
        !has(&g, |g| g.channel == 1023),
        "a data GTC was taken: {g:?}"
    );
    assert_eq!(voice_mode(Proto::Mpt1327), "nfm");
}

#[test]
fn motorola_type_ii_grants_carry_the_channel() {
    let (g, d) = grants("motorola_type_ii", 8.0, &ChannelPlan::default());
    // the demo scene: TG 0x1230 on channel 0x010 analog, TG 0x2340 digital (P25 voice), TG 0x0450
    let tg = |t: i64, p: Proto| {
        has(&g, |g| {
            g.tg == t && g.proto == p && g.channel > 0 && g.freq_hz > 800e6
        })
    };
    assert!(tg(0x1230, Proto::MotorolaTypeII), "{g:?}\n{d:?}");
    assert!(
        tg(0x2340, Proto::P25p1),
        "a digital call is P25 voice: {g:?}"
    );
    assert!(tg(0x0450, Proto::MotorolaTypeII), "{g:?}");
    assert!(has(&g, |g| g.tg == 0x1230 && g.src == 12345));
    // a call's grant is given again while its updates go on, not on every update
    let n = g.iter().filter(|g| g.tg == 0x1230).count();
    assert!((1..=2).contains(&n), "{n} grants for one 1.6 s call");
}

#[test]
fn edacs_assignments_are_grants() {
    let mut plan = ChannelPlan::default();
    for lcn in 1..=5 {
        plan.set_channel(lcn, 451.0e6 + lcn as f64 * 25e3);
    }
    let (g, d) = grants("edacs_trunking", 6.0, &plan);
    assert!(
        has(&g, |g| g.proto == Proto::Edacs
            && g.tg == 777
            && g.src == 4321
            && g.group
            && g.freq_hz == 451.075e6),
        "{g:?}\n{d:?}"
    );
    assert!(has(&g, |g| g.tg == 1234 && !g.group && g.channel == 4));
    assert!(has(&g, |g| g.tg == 100 && g.emergency && g.channel == 5));
}

#[test]
fn ltr_user_words_are_grants() {
    let mut plan = ChannelPlan::default();
    plan.set_channel(5, 460.5e6);
    let (g, d) = grants("ltr_trunking", 8.0, &plan);
    // word area 0, go to 5, home 1, id 101: talkgroup 0-01-101
    assert!(
        has(&g, |g| g.proto == Proto::Ltr
            && g.tg == 1101
            && g.channel == 5
            && g.freq_hz == 460.5e6),
        "{g:?}\n{d:?}"
    );
    // the callsign word (id 254) and the idle word (id 255) are no grants
    assert!(!has(&g, |g| g.tg % 1000 >= 254), "{g:?}");
}
