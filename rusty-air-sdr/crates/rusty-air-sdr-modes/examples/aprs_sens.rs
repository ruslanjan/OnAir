// SPDX-License-Identifier: GPL-3.0-or-later
//! Sensitivity of the APRS (AX.25, 1200 baud AFSK on FM) receiver: the share
//! of frames decoded at each carrier-to-noise ratio, and the frames it makes
//! up. Every frame is a new one (random callsign, position and comment), so
//! the count is per frame and nothing repeats.
//!
//! ```text
//! cargo run --profile ci -p rusty-air-sdr-modes --no-default-features --example aprs_sens -- \
//!     --snr 3:9:0.5 --frames 400 [--twist DB] [--dev HZ] [--offset HZ] [--ppm N] [--flags N] [--seed N]
//!     --noise-only SECONDS      white noise only: every decode is a false one
//!     --bench SECONDS           processor time for that much signal (frames in noise at the first --snr)
//!     --audio FILE.wav          receiver audio (16 bit mono WAV, e.g. a TNC test CD track), optional --snr
//! ```
//!
//! The ratio is carrier power over the noise in 12.5 kHz (`ModeInfo::bandwidth`),
//! as in `docs/PERFORMANCE.md`. `--twist` is the deviation of the 2200 Hz tone
//! relative to the 1200 Hz tone (0: flat, +6: pre-emphasised transmitter into a
//! flat receiver). An audio file is put on an FM carrier (3 kHz peak) first,
//! then treated like a signal off the air. With `--snr` it is received
//! `--frames` times at each ratio with new noise.

use rusty_air_sdr_ax25::frame::fcs;
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rusty_air_sdr_modes::aprs::AprsReceiver;
use std::collections::HashSet;
use std::f64::consts::PI;

const RATE: f64 = 48_000.0;
const WIDTH: f64 = 12_500.0;
const AMP: f64 = 0.5;

struct Rng(u64);
impl Rng {
    fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }
    fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uniform(), self.uniform());
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()
    }
}

struct Opt {
    snr: (f64, f64, f64),
    frames: usize,
    twist_db: f64,
    dev: f64,
    offset: f64,
    ppm: f64,
    flags: usize,
    seed: u64,
    noise_only: f64,
    bench: f64,
    audio: Option<String>,
    has_snr: bool,
}

fn options() -> Opt {
    let mut o = Opt {
        snr: (3.0, 9.0, 0.5),
        frames: 400,
        twist_db: 0.0,
        dev: 3000.0,
        offset: 0.0,
        ppm: 0.0,
        flags: 32,
        seed: 1,
        noise_only: 0.0,
        bench: 0.0,
        audio: None,
        has_snr: false,
    };
    let a: Vec<String> = std::env::args().skip(1).collect();
    let mut i = 0;
    while i + 1 < a.len() {
        let v = &a[i + 1];
        let num = || {
            v.parse::<f64>()
                .unwrap_or_else(|_| panic!("bad number {v}"))
        };
        match a[i].as_str() {
            "--snr" => {
                let p: Vec<f64> = v.split(':').map(|x| x.parse().expect("snr")).collect();
                o.snr = match p.len() {
                    1 => (p[0], p[0], 1.0),
                    2 => (p[0], p[1], 1.0),
                    _ => (p[0], p[1], p[2]),
                };
                o.has_snr = true;
            }
            "--frames" => o.frames = num() as usize,
            "--twist" => o.twist_db = num(),
            "--dev" => o.dev = num(),
            "--offset" => o.offset = num(),
            "--ppm" => o.ppm = num(),
            "--flags" => o.flags = num() as usize,
            "--seed" => o.seed = num() as u64,
            "--noise-only" => o.noise_only = num(),
            "--bench" => o.bench = num(),
            "--audio" => o.audio = Some(v.clone()),
            x => panic!("unknown option {x}"),
        }
        i += 2;
    }
    o
}

fn put_addr(o: &mut Vec<u8>, call: &str, ssid: u8, last: bool) {
    let b = call.as_bytes();
    for i in 0..6 {
        o.push(b.get(i).copied().unwrap_or(b' ') << 1);
    }
    o.push(0x60 | (ssid << 1) | last as u8);
}

/// A position report of a random station: the frame bytes with FCS and its TNC2 line.
fn random_frame(r: &mut Rng) -> (Vec<u8>, String) {
    let letter = |r: &mut Rng| (b'A' + r.below(26) as u8) as char;
    let call = format!(
        "{}{}{}{}{}",
        letter(r),
        letter(r),
        r.below(10),
        letter(r),
        letter(r)
    );
    let ssid = r.below(16) as u8;
    let words = [
        "mobile",
        "QRV 145.500",
        "home",
        "solar 13.8V",
        "net 2100",
        "igate",
        "73",
        "wx stn",
        "/A=001234",
    ];
    let mut info = format!(
        "!{:02}{:02}.{:02}N/{:03}{:02}.{:02}W>{:03}/{:03}",
        r.below(90),
        r.below(60),
        r.below(100),
        r.below(180),
        r.below(60),
        r.below(100),
        r.below(360),
        r.below(100)
    );
    for _ in 0..r.below(4) {
        info.push(' ');
        info.push_str(words[r.below(words.len() as u64) as usize]);
    }
    let mut o = Vec::new();
    put_addr(&mut o, "APRS", 0, false);
    put_addr(&mut o, &call, ssid, false);
    put_addr(&mut o, "WIDE1", 1, false);
    put_addr(&mut o, "WIDE2", 1, true);
    o.push(0x03);
    o.push(0xF0);
    o.extend_from_slice(info.as_bytes());
    let c = fcs(&o);
    o.push((c & 0xFF) as u8);
    o.push((c >> 8) as u8);
    let from = if ssid == 0 {
        call
    } else {
        format!("{call}-{ssid}")
    };
    (o, format!("{from}>APRS,WIDE1-1,WIDE2-1:{info}"))
}

/// NRZI line levels of a frame between flags.
fn levels(bytes: &[u8], pre: usize) -> Vec<u8> {
    let flag = [0u8, 1, 1, 1, 1, 1, 1, 0];
    let mut v = Vec::new();
    for _ in 0..pre {
        v.extend_from_slice(&flag);
    }
    let mut ones = 0;
    for &b in bytes {
        for k in 0..8 {
            let bit = (b >> k) & 1;
            v.push(bit);
            ones = if bit == 1 { ones + 1 } else { 0 };
            if ones == 5 {
                v.push(0);
                ones = 0;
            }
        }
    }
    for _ in 0..3 {
        v.extend_from_slice(&flag);
    }
    let mut lv = 1u8;
    v.iter()
        .map(|&b| {
            if b == 0 {
                lv ^= 1;
            }
            lv
        })
        .collect()
}

/// Continuous-phase AFSK audio (peak 1 on the mark tone) of the levels.
fn afsk(levels: &[u8], o: &Opt, tone: &mut f64, out: &mut Vec<f32>) {
    let baud = 1200.0 * (1.0 + o.ppm * 1e-6);
    let space = 10f64.powf(o.twist_db / 20.0);
    // the louder tone has the full deviation
    let norm = 1.0 / space.max(1.0);
    let n = (levels.len() as f64 * RATE / baud).ceil() as usize;
    for i in 0..n {
        let k = ((i as f64 * baud / RATE) as usize).min(levels.len() - 1);
        let mark = levels[k] != 0;
        *tone += 2.0 * PI * if mark { 1200.0 } else { 2200.0 } / RATE;
        if *tone > 2.0 * PI {
            *tone -= 2.0 * PI;
        }
        out.push((tone.sin() * norm * if mark { 1.0 } else { space }) as f32);
    }
}

/// FM: `audio` of peak 1 gives `dev` Hz; samples where `on` is false are silent (no carrier).
fn fm(audio: &[f32], on: &[bool], dev: f64, offset: f64) -> Vec<Complex32> {
    let mut theta = 0.0f64;
    audio
        .iter()
        .zip(on)
        .map(|(&a, &on)| {
            theta += 2.0 * PI * (dev * a as f64 + offset) / RATE;
            if theta > PI {
                theta -= 2.0 * PI;
            } else if theta < -PI {
                theta += 2.0 * PI;
            }
            if on {
                Complex32::new((AMP * theta.cos()) as f32, (AMP * theta.sin()) as f32)
            } else {
                Complex32::default()
            }
        })
        .collect()
}

fn add_noise(x: &mut [Complex32], snr_db: f64, r: &mut Rng) {
    let pn = AMP * AMP / 10f64.powf(snr_db / 10.0) * (RATE / WIDTH);
    let sigma = (pn / 2.0).sqrt();
    for v in x.iter_mut() {
        *v += Complex32::new((sigma * r.gauss()) as f32, (sigma * r.gauss()) as f32);
    }
}

fn receive(x: &[Complex32]) -> Vec<String> {
    let mut rx = AprsReceiver::new();
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        all.extend(out.decodes.drain(..).map(|d| d.summary));
    }
    all
}

fn read_wav(path: &str) -> (Vec<f32>, f64) {
    let b = std::fs::read(path).expect("read audio file");
    assert!(
        b.len() > 44 && &b[..4] == b"RIFF" && &b[8..12] == b"WAVE",
        "not a WAV file"
    );
    let (mut p, mut rate, mut ch, mut bits) = (12usize, 0u32, 1u16, 16u16);
    while p + 8 <= b.len() {
        let n = u32::from_le_bytes([b[p + 4], b[p + 5], b[p + 6], b[p + 7]]) as usize;
        let body = &b[p + 8..(p + 8 + n).min(b.len())];
        if &b[p..p + 4] == b"fmt " {
            ch = u16::from_le_bytes([body[2], body[3]]);
            rate = u32::from_le_bytes([body[4], body[5], body[6], body[7]]);
            bits = u16::from_le_bytes([body[14], body[15]]);
        } else if &b[p..p + 4] == b"data" {
            assert!(bits == 16 || bits == 8, "8 or 16 bit PCM only");
            let step = (bits as usize / 8) * ch as usize;
            let x = body
                .chunks_exact(step)
                .map(|s| {
                    if bits == 16 {
                        i16::from_le_bytes([s[0], s[1]]) as f32 / 32768.0
                    } else {
                        (s[0] as f32 - 128.0) / 128.0
                    }
                })
                .collect();
            return (x, rate as f64);
        }
        p += 8 + n + (n & 1);
    }
    panic!("no data chunk");
}

/// Linear resampling to 48 kHz (the audio is far below both Nyquist rates).
fn to_48k(x: &[f32], rate: f64) -> Vec<f32> {
    if (rate - RATE).abs() < 1.0 {
        return x.to_vec();
    }
    let n = (x.len() as f64 * RATE / rate) as usize;
    (0..n)
        .map(|i| {
            let t = i as f64 * rate / RATE;
            let k = t as usize;
            let f = (t - k as f64) as f32;
            let a = x[k.min(x.len() - 1)];
            let b = x[(k + 1).min(x.len() - 1)];
            a + f * (b - a)
        })
        .collect()
}

fn main() {
    let o = options();
    let mut r = Rng(0x9E37_79B9_7F4A_7C15 ^ o.seed.wrapping_mul(0x1234_5678_9ABC_DEF1));
    if o.bench > 0.0 {
        // processor time of the receiver alone: a minute of frames in noise, made first, received over and over
        let mut audio = Vec::new();
        let mut on = Vec::new();
        let mut tone = 0.0;
        while audio.len() < 60 * 48_000 {
            let gap = 4800 + r.below(4800) as usize;
            audio.resize(audio.len() + gap, 0.0);
            on.resize(audio.len(), false);
            let (bytes, _) = random_frame(&mut r);
            afsk(&levels(&bytes, o.flags), &o, &mut tone, &mut audio);
            on.resize(audio.len(), true);
        }
        let mut x = fm(&audio, &on, o.dev, o.offset);
        add_noise(&mut x, o.snr.0, &mut r);
        let mut rx = AprsReceiver::new();
        let mut out = RxOutput::default();
        let (mut secs, mut frames) = (0.0, 0usize);
        let t = std::time::Instant::now();
        while secs < o.bench {
            for c in x.chunks(4096) {
                out.clear();
                rx.process(c, &mut out);
                frames += out.decodes.len();
            }
            secs += x.len() as f64 / RATE;
        }
        frames += rx.flush().decodes.len();
        let took = t.elapsed().as_secs_f64();
        println!(
            "{secs:.0} s of signal at {:.1} dB in {took:.2} s: {:.0} times real time, {:.2} % of one core, {frames} frames",
            o.snr.0,
            secs / took,
            100.0 * took / secs
        );
        return;
    }
    if o.noise_only > 0.0 {
        // blocks of 60 s, each a new receiver would hide nothing: one receiver over all of it
        let mut rx = AprsReceiver::new();
        let mut out = RxOutput::default();
        let mut n = 0usize;
        let total = (o.noise_only * RATE) as usize;
        let mut buf = vec![Complex32::default(); 48_000];
        let mut done = 0;
        while done < total {
            for v in buf.iter_mut() {
                *v = Complex32::new((0.3 * r.gauss()) as f32, (0.3 * r.gauss()) as f32);
            }
            out.clear();
            rx.process(&buf, &mut out);
            for d in &out.decodes {
                println!("false: {}", d.summary);
            }
            n += out.decodes.len();
            done += buf.len();
        }
        println!(
            "noise only, {:.0} s: {n} decodes; status: {}",
            o.noise_only,
            rx.status().text
        );
        return;
    }
    if let Some(path) = &o.audio {
        let (x, rate) = read_wav(path);
        let x = to_48k(&x, rate);
        // the level of the tones: the median of the peaks of 50 ms blocks (squelch bursts are much louder);
        // what is louder is cut at 5 kHz, as a transmitter's limiter does
        let mut peaks: Vec<f32> = x
            .chunks(2400)
            .map(|c| c.iter().fold(0.0f32, |m, v| m.max(v.abs())))
            .collect();
        peaks.sort_by(f32::total_cmp);
        let peak = peaks[peaks.len() / 2].max(1e-6);
        // a second without a carrier first, as when a squelch-less receiver waits for the transmission
        let mut on = vec![false; 48_000];
        let mut x: Vec<f32> = on
            .iter()
            .map(|_| 0.0)
            .chain(x.iter().map(|v| (v / peak).clamp(-1.67, 1.67)))
            .collect();
        on.resize(x.len(), true);
        x.resize(x.len() + 24_000, 0.0);
        on.resize(x.len(), false);
        let clean = fm(&x, &on, o.dev, o.offset);
        let snrs: Vec<Option<f64>> = if o.has_snr {
            steps(o.snr).into_iter().map(Some).collect()
        } else {
            vec![None]
        };
        for s in snrs {
            let Some(s) = s else {
                let got = receive(&clean);
                let uniq: HashSet<&String> = got.iter().collect();
                println!("no noise: {} frames ({} different)", got.len(), uniq.len());
                continue;
            };
            let mut n = 0;
            for _ in 0..o.frames {
                let mut y = clean.clone();
                add_noise(&mut y, s, &mut r);
                n += receive(&y).len();
            }
            println!(
                "{s:5.1} dB: {:.2} frames a pass ({} passes)",
                n as f64 / o.frames as f64,
                o.frames
            );
        }
        return;
    }
    println!("snr_db\tframes\tdecoded\tshare\tfalse");
    for s in steps(o.snr) {
        let mut audio = Vec::new();
        let mut on = Vec::new();
        let mut want = HashSet::new();
        let mut tone = 0.0;
        for _ in 0..o.frames {
            let gap = 4800 + r.below(4800) as usize;
            audio.resize(audio.len() + gap, 0.0);
            on.resize(audio.len(), false);
            let (bytes, line) = random_frame(&mut r);
            afsk(&levels(&bytes, o.flags), &o, &mut tone, &mut audio);
            on.resize(audio.len(), true);
            want.insert(line);
        }
        audio.resize(audio.len() + 9600, 0.0);
        on.resize(audio.len(), false);
        let mut x = fm(&audio, &on, o.dev, o.offset);
        add_noise(&mut x, s, &mut r);
        let got = receive(&x);
        let good: HashSet<&String> = got.iter().filter(|g| want.contains(*g)).collect();
        let bad = got.iter().filter(|g| !want.contains(*g)).count();
        println!(
            "{s:.1}\t{}\t{}\t{:.3}\t{bad}",
            want.len(),
            good.len(),
            good.len() as f64 / want.len() as f64
        );
        for g in got.iter().filter(|g| !want.contains(*g)) {
            println!("false: {g}");
        }
    }
}

fn steps((a, b, st): (f64, f64, f64)) -> Vec<f64> {
    let mut v = Vec::new();
    let mut s = a;
    while s <= b + 1e-9 {
        v.push(s);
        s += st.max(0.05);
    }
    v
}
