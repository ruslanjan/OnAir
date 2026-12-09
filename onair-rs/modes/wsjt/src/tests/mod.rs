// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the slot decoders and of the receiver. Every signal is made by the crate's own generator; the noise is a
//! deterministic Gaussian PRNG; SNR is in 2500 Hz, as WSJT-X states it.

use crate::common::{AUDIO_RATE, DecState, FtxDecode, Slot, decode_slot};
use crate::rx::{MAX_JOBS, SlotClock, WsjtRx};
use crate::signal::{GenOptions, WsjtGen, add_transmission, test_stations};
use crate::wave::{Mode, spec_cfg};
use onair_core::{Complex32, Generator, ModeId, Receiver, RxOutput};
use std::collections::BTreeSet;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// Deterministic Gaussian noise (xorshift + Box-Muller).
pub struct Noise(u64);
impl Noise {
    pub fn new(seed: u64) -> Noise {
        Noise(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    fn uni(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
    }
    pub fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uni(), self.uni());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
}

/// The noise sigma (per real sample at 12 kHz) that puts a real sinusoid of amplitude `amp` at `snr_db` in 2500 Hz.
/// For complex noise, each of I and Q takes sqrt(2) times this.
pub fn sigma_for(amp: f64, snr_db: f64) -> f64 {
    let ps = amp * amp / 2.0;
    (ps / 10f64.powf(snr_db / 10.0) / (2500.0 / 6000.0)).sqrt()
}

/// How a test slot is made.
#[derive(Clone, Copy)]
struct Make {
    mode: Mode,
    sub: usize,
    period: f64,
    /// SNR of the 0 dB station (99: no noise).
    snr: f64,
    /// Added to every station's frequency, Hz.
    offset_hz: f64,
    /// The sender's sample clock runs fast by this many parts per million.
    ppm: f64,
}

impl Make {
    fn new(mode: Mode, snr: f64) -> Make {
        Make {
            mode,
            sub: 0,
            period: 0.0,
            snr,
            offset_hz: 0.0,
            ppm: 0.0,
        }
    }
}

/// One slot of the test stations as real USB audio from 3 s before the slot to 3 s after it.
fn make_slot(m: Make) -> Slot {
    let sp = spec_cfg(m.mode, m.sub, m.period);
    let pre = 3.0;
    let n = ((sp.period + 2.0 * pre) * AUDIO_RATE) as usize;
    let mut c = vec![Complex32::default(); n];
    // a sender whose clock is fast by ppm makes everything at a rate that is ppm high, read here at 12 kHz
    let rate = AUDIO_RATE * (1.0 + m.ppm * 1e-6);
    for s in test_stations(m.mode) {
        let amp = 0.5 * 10f64.powf(s.rel_db / 20.0);
        let t = if m.mode == Mode::Msk144 {
            pre
        } else {
            pre + sp.t0 + s.dt
        };
        assert!(add_transmission(
            m.mode,
            s.msg,
            s.hz + m.offset_hz,
            amp,
            rate,
            t,
            m.sub,
            sp.period,
            &mut c
        ));
    }
    let mut nz = Noise::new(7);
    let sig = if m.snr < 90.0 {
        sigma_for(0.5, m.snr)
    } else {
        0.0
    };
    let mut sl = Slot::new(
        m.mode,
        c.iter().map(|v| v.re + (sig * nz.gauss()) as f32).collect(),
        -pre,
    );
    sl.sub = m.sub;
    sl.period = sp.period;
    sl.dt_min = -crate::wave::dt_low(m.mode, sp.period);
    sl.dt_max = crate::wave::dt_range(m.mode, sp.period);
    sl
}

fn msgs(d: &[FtxDecode]) -> BTreeSet<String> {
    d.iter().map(|x| x.msg.clone()).collect()
}

/// Decodes a test slot and checks: every station at `min_rel_db` or stronger decoded, nothing that was not sent.
fn check(m: Make, min_rel_db: f64) -> Vec<FtxDecode> {
    let d = decode_slot(&make_slot(m), &mut DecState::default());
    let got = msgs(&d);
    let sent: BTreeSet<String> = test_stations(m.mode)
        .iter()
        .map(|s| s.msg.to_owned())
        .collect();
    for s in test_stations(m.mode) {
        if s.rel_db >= min_rel_db {
            assert!(
                got.contains(s.msg),
                "{:?} at {} dB: {} ({} dB) not decoded; got {got:?}",
                m.mode,
                m.snr,
                s.msg,
                m.snr + s.rel_db
            );
        }
    }
    for g in &got {
        assert!(sent.contains(g), "{:?}: false decode {g:?}", m.mode);
    }
    d
}

// ---------------------------------------------------------------- the slot decoders at a stated SNR
// The 0 dB station at -5 dB in 2500 Hz; the weakest stations are 10 to 14 dB below it (see `test_stations`).

#[test]
fn ft8_all_stations_at_minus_5_db() {
    let d = check(Make::new(Mode::Ft8, -5.0), -99.0);
    // the weakest, "CQ JA1XYZ PM95", is at -19 dB
    let w = d
        .iter()
        .find(|x| x.msg == "CQ JA1XYZ PM95")
        .map(|x| x.snr_db);
    assert!(
        w.is_some_and(|s| (-23.0..=-15.0).contains(&s)),
        "reported SNR {w:?}"
    );
    let s = d
        .iter()
        .find(|x| x.msg == "CQ K1ABC FN42")
        .map(|x| (x.snr_db, x.dt, x.hz));
    assert!(
        s.is_some_and(|(snr, dt, hz)| (snr + 5.0).abs() <= 3.0
            && dt.abs() < 0.05
            && (hz - 600.0).abs() < 1.0),
        "{s:?}"
    );
}

#[test]
fn ft8_threshold_minus_18_db() {
    // the 0 dB station at -15, the -3 dB one at -18
    check(Make::new(Mode::Ft8, -15.0), -3.0);
}

#[test]
fn ft4_all_stations_at_minus_5_db() {
    check(Make::new(Mode::Ft4, -5.0), -99.0);
}

#[test]
fn ft4_strong_signals() {
    // noise far below the signals: a partial Costas match seconds away used to win the sync search
    check(Make::new(Mode::Ft4, 20.0), -99.0);
}

#[test]
fn ft2_all_stations_at_minus_5_db() {
    check(Make::new(Mode::Ft2, -5.0), -99.0);
}

#[test]
fn wspr_all_stations_at_minus_5_db() {
    let d = check(Make::new(Mode::Wspr, -5.0), -99.0);
    let k = d.iter().find(|x| x.msg == "K1ABC FN42 37");
    assert!(k.is_some_and(|x| x.dbm == Some(37) && x.grid == "FN42"));
    // the hashed call of "<K1ABC> FN42AX 37" is known from the plain message in the same slot
    assert!(
        d.iter()
            .any(|x| x.msg == "<K1ABC> FN42AX 37" && x.grid == "FN42AX")
    );
}

#[test]
fn jt65_all_stations_at_minus_5_db() {
    check(Make::new(Mode::Jt65, -5.0), -99.0);
}

#[test]
fn jt9_all_stations_at_minus_5_db() {
    check(Make::new(Mode::Jt9, -5.0), -99.0);
}

#[test]
fn jt4_all_stations_at_minus_5_db() {
    check(Make::new(Mode::Jt4, -5.0), -99.0);
}

#[test]
fn q65_all_stations_at_minus_5_db() {
    check(Make::new(Mode::Q65, -5.0), -99.0);
}

#[test]
fn fst4_all_stations_at_minus_5_db() {
    check(Make::new(Mode::Fst4, -5.0), -99.0);
}

#[test]
fn fst4w_all_stations_at_minus_5_db() {
    let d = check(Make::new(Mode::Fst4w, -5.0), -99.0);
    assert!(
        d.iter()
            .any(|x| x.msg == "K1ABC FN42 37" && x.dbm == Some(37))
    );
}

#[test]
fn msk144_ping_at_0_db() {
    let d = check(Make::new(Mode::Msk144, 0.0), 0.0);
    // the frequency is that of the lower tone (fc - 500 Hz), as for the other modes; dt is the time of the ping
    assert!(
        d.iter()
            .all(|x| (x.hz - 1000.0).abs() < 5.0 && (0.0..15.0).contains(&x.dt)),
        "{d:?}"
    );
}

#[test]
fn sub_modes_and_periods() {
    let mut m = Make::new(Mode::Jt65, -5.0);
    m.sub = 2; // JT65C
    check(m, -3.0);
    let mut m = Make::new(Mode::Q65, -5.0);
    m.sub = 1; // Q65-15B
    m.period = 15.0;
    check(m, -3.0);
}

// ---------------------------------------------------------------- frequency and clock-rate offsets

#[test]
fn frequency_offset() {
    let mut m = Make::new(Mode::Ft8, -5.0);
    m.offset_hz = 137.3;
    let d = check(m, -99.0);
    let k = d.iter().find(|x| x.msg == "CQ K1ABC FN42").map(|x| x.hz);
    assert!(k.is_some_and(|hz| (hz - 737.3).abs() < 1.0), "{k:?}");
    let mut m = Make::new(Mode::Jt9, -5.0);
    m.offset_hz = -73.1;
    check(m, -99.0);
}

#[test]
fn clock_rate_offset() {
    // the sender's sound card 300 ppm fast: FT8 drifts 4.5 ms and 0.2 Hz over the slot, WSPR 33 ms and 0.4 Hz
    let mut m = Make::new(Mode::Ft8, -5.0);
    m.ppm = 300.0;
    check(m, -99.0);
    let mut m = Make::new(Mode::Wspr, -5.0);
    m.ppm = 300.0;
    check(m, -99.0);
}

// ---------------------------------------------------------------- the receiver

/// A slot-aligned UTC time (a multiple of 15, 60 and 120 s).
const T0: f64 = 1_700_000_040.0;

/// Complex baseband of the generator of `mode` with complex noise (0 dB station at `snr`).
fn baseband(mode: Mode, secs: f64, snr: f64, seed: u64) -> Vec<Complex32> {
    let mut g = WsjtGen::new(ModeId("test"), GenOptions::new(mode));
    let mut v = vec![Complex32::default(); (secs * AUDIO_RATE) as usize];
    g.generate(&mut v);
    let sig = sigma_for(0.5, snr) * std::f64::consts::SQRT_2;
    let mut nz = Noise::new(seed);
    for x in &mut v {
        *x += Complex32::new((sig * nz.gauss()) as f32, (sig * nz.gauss()) as f32);
    }
    v
}

fn feed(
    rx: &mut WsjtRx,
    x: &[Complex32],
    block: usize,
    out: &mut Vec<onair_core::Decode>,
    tables: &mut usize,
) {
    let mut o = RxOutput::default();
    for c in x.chunks(block.max(1)) {
        rx.process(c, &mut o);
        out.append(&mut o.decodes);
        *tables += o.tables.len();
        o.clear();
    }
}

fn rx_of(id: &'static str, mirrored: bool) -> WsjtRx {
    let mut rx = WsjtRx::new(ModeId(id))
        .with_clock(SlotClock::StreamStart(T0))
        .inline();
    if !mirrored && rx.params().iter().any(|p| p.key == "mirrored") {
        rx.set_param("mirrored", "false").unwrap_or_default();
    }
    rx
}

#[test]
fn receiver_ft8_end_to_end() {
    let mut rx = rx_of("ft8", false);
    rx.set_tuning(14_074_000.0, 0.0);
    let x = baseband(Mode::Ft8, 2.0 * 15.0 + 2.0, -5.0, 3);
    let (mut d, mut t) = (Vec::new(), 0);
    feed(&mut rx, &x, 4096, &mut d, &mut t);
    let sent: BTreeSet<&str> = test_stations(Mode::Ft8).iter().map(|s| s.msg).collect();
    let field = |dd: &onair_core::Decode, k: &str| {
        dd.fields
            .iter()
            .find(|(a, _)| a == k)
            .map(|(_, v)| v.clone())
    };
    // two whole slots: every station twice
    for s in &sent {
        assert_eq!(
            d.iter()
                .filter(|x| field(x, "message").as_deref() == Some(*s))
                .count(),
            2,
            "{s}: {d:#?}"
        );
    }
    let k = d
        .iter()
        .find(|x| field(x, "message").as_deref() == Some("CQ K1ABC FN42"))
        .expect("CQ K1ABC");
    let (lat, lon) = k.position.expect("position from FN42");
    assert!(
        (lat - 42.5).abs() < 0.01 && (lon + 71.0).abs() < 0.01,
        "{lat} {lon}"
    );
    assert_eq!(field(k, "call").as_deref(), Some("K1ABC"));
    assert_eq!(field(k, "rf_hz").as_deref(), Some("14074600"));
    assert!(field(k, "slot_utc").is_some_and(|s| s.ends_with("00") || s.ends_with("15")));
    let dt: f64 = field(k, "dt_s").and_then(|v| v.parse().ok()).unwrap_or(9.0);
    assert!(dt.abs() < 0.1, "dt {dt}");
    assert!(
        d.iter()
            .filter(|x| x.position.is_some())
            .all(|x| field(x, "grid").is_some())
    );
    assert!(t >= 2);
    let st = rx.stations();
    assert!(
        st.iter().any(|(c, g)| c == "K1ABC" && g == "FN42"),
        "{st:?}"
    );
    assert!(
        st.iter().any(|(c, g)| c == "JA1XYZ" && g == "PM95"),
        "{st:?}"
    );
    assert!(rx.status().decodes >= 16);
}

#[test]
fn receiver_block_sizes_give_the_same_decodes() {
    let x = baseband(Mode::Ft2, 3.0 * 3.75 + 1.5, -3.0, 5);
    let mut all = Vec::new();
    for block in [1, 37, 4096] {
        let mut rx = rx_of("ft2", false);
        let (mut d, mut t) = (Vec::new(), 0);
        feed(&mut rx, &x, block, &mut d, &mut t);
        let mut s: Vec<String> = d.iter().map(|x| x.summary.clone()).collect();
        s.sort();
        assert!(s.len() >= 6, "block {block}: {s:?}");
        all.push(s);
    }
    assert_eq!(all[0], all[1]);
    assert_eq!(all[1], all[2]);
}

#[test]
fn receiver_injected_clock_mid_slot() {
    // a clock that runs with the samples fed, starting 6 s into a slot: the first (partial) slot is skipped, the next
    // one decoded with its UTC start
    let fed = Arc::new(AtomicU64::new(0));
    let f2 = fed.clone();
    let start = T0 + 6.0;
    let clock = SlotClock::Func(Arc::new(move || {
        start + f2.load(Ordering::Relaxed) as f64 / AUDIO_RATE
    }));
    let mut rx = WsjtRx::new(ModeId("ft4")).with_clock(clock).inline();
    rx.set_param("mirrored", "false").unwrap_or_default();
    // the generator's slot starts at sample 0: shift it so that sample 0 is 6 s into a slot
    let mut x = baseband(Mode::Ft4, 2.0 * 7.5 + 6.0 + 3.0, -3.0, 9);
    x.drain(..(6.0 * AUDIO_RATE) as usize);
    let mut o = RxOutput::default();
    let mut slots = BTreeSet::new();
    for c in x.chunks(960) {
        fed.fetch_add(c.len() as u64, Ordering::Relaxed);
        rx.process(c, &mut o);
        for d in o.decodes.drain(..) {
            slots.insert(
                d.fields
                    .iter()
                    .find(|(k, _)| k == "slot_utc")
                    .map(|(_, v)| v.clone())
                    .unwrap_or_default(),
            );
        }
    }
    // T0 = 22:14:00 UTC; slots at 22:14:07.5 (the first complete one) and 22:14:15
    let want: BTreeSet<String> = ["221407", "221415"]
        .iter()
        .map(|s| (*s).to_owned())
        .collect();
    assert_eq!(slots, want);
}

#[test]
fn receiver_clock_jump_is_bounded() {
    // the clock jumps a day ahead and a year back: never more than MAX_JOBS slots queued, process returns at once
    let now = Arc::new(AtomicU64::new(T0.to_bits()));
    let n2 = now.clone();
    let clock = SlotClock::Func(Arc::new(move || f64::from_bits(n2.load(Ordering::Relaxed))));
    let mut rx = WsjtRx::new(ModeId("ft2")).with_clock(clock);
    let x = vec![Complex32::default(); 1200];
    let mut o = RxOutput::default();
    let t = Instant::now();
    let mut t_sim = T0;
    for i in 0..200 {
        t_sim += 0.1;
        if i == 50 {
            t_sim += 86_400.0;
        }
        if i == 120 {
            t_sim -= 365.0 * 86_400.0;
        }
        if i == 150 {
            t_sim = f64::NAN;
        }
        if i == 160 {
            t_sim = T0 + 1e12;
        }
        now.store(t_sim.to_bits(), Ordering::Relaxed);
        rx.process(&x, &mut o);
        assert!(rx.pending() <= MAX_JOBS + 1, "pending {}", rx.pending());
    }
    assert!(t.elapsed() < Duration::from_secs(20));
    let _ = rx.status();
}

#[test]
fn receiver_worker_thread() {
    let mut rx = WsjtRx::new(ModeId("ft2")).with_clock(SlotClock::StreamStart(T0));
    rx.set_param("mirrored", "false").unwrap_or_default();
    let x = baseband(Mode::Ft2, 3.75 + 1.5, -3.0, 2);
    let mut o = RxOutput::default();
    for c in x.chunks(1000) {
        rx.process(c, &mut o);
    }
    assert!(rx.wait_idle(Duration::from_secs(30)));
    rx.process(&[], &mut o);
    let got: BTreeSet<String> = o
        .decodes
        .iter()
        .filter_map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "message")
                .map(|(_, v)| v.clone())
        })
        .collect();
    assert!(got.contains("CQ K1ABC FN42"), "{got:?}");
    assert_eq!(o.tables.len(), 1);
    assert_eq!(o.tables[0].rows.len(), rx.stations().len());
}

#[test]
fn receiver_settings() {
    for def in crate::MODES {
        let mut rx = WsjtRx::new(def.info.id);
        for p in rx.params() {
            assert!(
                rx.set_param(&p.key, &p.value).is_ok(),
                "{} {}",
                def.info.id.as_str(),
                p.key
            );
            assert!(rx.set_param(&p.key, "nonsense").is_err());
        }
        assert!(rx.set_param("nope", "1").is_err());
    }
    let mut rx = WsjtRx::new(ModeId("fst4"));
    assert!(rx.set_param("variant", "FST4W").is_ok());
    assert!(
        rx.params()
            .iter()
            .any(|p| p.key == "period" && p.value == "120")
    );
    assert!(rx.set_param("period", "15").is_err());
    assert!(rx.set_param("period", "300").is_ok());
    let mut rx = WsjtRx::new(ModeId("q65"));
    assert!(rx.set_param("submode", "E").is_ok() && rx.set_param("period", "30").is_ok());
    assert!(
        rx.status().text.starts_with("Q65-30E"),
        "{}",
        rx.status().text
    );
}

// ---------------------------------------------------------------- bad input

#[test]
fn bad_input_never_panics() {
    let mut nz = Noise::new(99);
    let rnd: Vec<Complex32> = (0..(20.0 * AUDIO_RATE) as usize)
        .map(|_| Complex32::new(nz.gauss() as f32, nz.gauss() as f32))
        .collect();
    let mut nan = rnd.clone();
    for (i, v) in nan.iter_mut().enumerate() {
        if i % 7 == 0 {
            *v = Complex32::new(f32::NAN, f32::INFINITY);
        }
        if i % 11 == 0 {
            *v = Complex32::new(1e30, -1e30);
        }
    }
    let mut o = RxOutput::default();
    for def in crate::MODES {
        let mut rx = (def.receiver)();
        rx.process(&[], &mut o);
        rx.process(&nan[..5000], &mut o);
        rx.reset();
        let _ = rx.status();
    }
    // whole slots of junk through the decoders of the short modes
    for id in ["ft8", "ft4", "ft2", "msk144"] {
        let mut rx = WsjtRx::new(ModeId(id))
            .with_clock(SlotClock::StreamStart(T0))
            .inline();
        for x in [&rnd, &nan] {
            rx.process(x, &mut o);
            rx.reset();
        }
    }
    assert!(o.decodes.is_empty(), "{:?}", o.decodes);
    // and every slot decoder on random audio (a minute: the 60 s modes; the 2 min ones are covered by the others' code)
    for mode in [
        Mode::Wspr,
        Mode::Jt65,
        Mode::Jt9,
        Mode::Jt4,
        Mode::Q65,
        Mode::Fst4,
        Mode::Fst4w,
    ] {
        let x: Vec<f32> = (0..(62.0 * AUDIO_RATE) as usize)
            .map(|_| nz.gauss() as f32)
            .collect();
        let d = decode_slot(&Slot::new(mode, x, -1.0), &mut DecState::default());
        assert!(d.is_empty(), "{mode:?}: {d:?}");
        let d = decode_slot(&Slot::new(mode, Vec::new(), 0.0), &mut DecState::default());
        assert!(d.is_empty());
        let d = decode_slot(
            &Slot::new(mode, vec![0.0; 100], f64::NAN),
            &mut DecState::default(),
        );
        assert!(d.is_empty());
    }
}

#[test]
fn mode_defs() {
    let ids: Vec<&str> = crate::MODES.iter().map(|d| d.info.id.as_str()).collect();
    assert_eq!(
        ids,
        [
            "ft8", "ft4", "ft2", "wspr", "jt65", "jt9", "q65", "fst4", "msk144", "jt4"
        ]
    );
    for d in crate::MODES {
        let i = &d.info;
        assert_eq!(i.group, "Amateur - Weak Signal");
        assert!(i.source_rate >= i.sample_rate && i.sample_rate == AUDIO_RATE);
        assert!((i.band_center - i.bandwidth / 2.0).abs() < 1e-9);
        assert_eq!((d.receiver)().mode(), i.id);
        let g = d.generator.expect("generator");
        let mut gen_ = g();
        let mut v = vec![Complex32::default(); 48_000];
        gen_.generate(&mut v);
        assert!(v.iter().all(|c| c.re.is_finite() && c.im.is_finite()));
    }
}

#[test]
fn mode_def_generator_with_system_aligned_clock() {
    // the registry's FT8 generator starts where the system clock is in the slot; a receiver whose injected clock runs
    // from the same moment with the samples decodes it
    let def = &crate::MODES[0];
    let t_start = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0);
    let mut g = (def.generator.expect("generator"))();
    let fed = Arc::new(AtomicU64::new(0));
    let f2 = fed.clone();
    let clock = SlotClock::Func(Arc::new(move || {
        t_start + f2.load(Ordering::Relaxed) as f64 / AUDIO_RATE
    }));
    let mut rx = WsjtRx::new(def.info.id).with_clock(clock).inline();
    rx.set_param("mirrored", "false").unwrap_or_default();
    let mut v = vec![Complex32::default(); 1200];
    let mut o = RxOutput::default();
    let mut got = BTreeSet::new();
    for _ in 0..((33.0 * AUDIO_RATE) as usize / v.len()) {
        g.generate(&mut v);
        fed.fetch_add(v.len() as u64, Ordering::Relaxed);
        rx.process(&v, &mut o);
        for d in o.decodes.drain(..) {
            got.insert(
                d.fields
                    .iter()
                    .find(|(k, _)| k == "message")
                    .map(|(_, v)| v.clone())
                    .unwrap_or_default(),
            );
        }
    }
    assert!(got.contains("CQ K1ABC FN42"), "{got:?}");
}
