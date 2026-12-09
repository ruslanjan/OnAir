// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Analyse IQ at `fs` samples per second, all six stages.
pub fn analyse(x: &[Cf], fs: f64, o: &Options) -> Analysis {
    let mut a = Analysis {
        fs,
        ..Default::default()
    };
    let x = sanitise(x);
    let co = ChannelOptions {
        min_gap_sec: o.min_gap_sec,
        ..Default::default()
    };
    let ch0 = measure_channel(&x, fs, &co);
    a.channel = ch0.clone();
    if ch0.bw99_hz <= 0.0 {
        a.log.push("1 channel: no signal above the noise".into());
        return a;
    }
    let bwc = ch0.bw99_hz * 1.25;
    let (mut xc, fs2) = if bwc * 2.0 < fs {
        channelise(&x, fs, ch0.offset_hz, bwc)
    } else {
        (mix(&x, fs, -ch0.offset_hz), fs)
    };
    let mut ch = measure_channel(&xc, fs2, &co);
    if ch.offset_hz.abs() > fs2 / 1024.0 {
        xc = mix(&xc, fs2, -ch.offset_hz);
    }
    ch.offset_hz += ch0.offset_hz;
    // the channel filter takes the out-of-band noise away: the floor must
    // come from the full capture
    ch.snr_db = ch0.snr_db;
    a.channel = ch.clone();
    a.fs = fs2;
    a.log.push(format!(
        "1 channel: {:.0} Hz wide (99 %), -3 dB {:.0} Hz, carrier {:+.0} Hz, SNR {:.1} dB, {} burst(s), duty {:.0} %{}",
        ch.bw99_hz,
        ch.bw3db_hz,
        ch.offset_hz,
        ch.snr_db,
        ch.bursts.len(),
        ch.duty_cycle * 100.0,
        if ch.continuous { " (continuous)" } else { "" }
    ));
    if ch.burst_period_sec > 0.0 {
        a.log.push(format!(
            "  bursts repeat every {:.2} ms",
            ch.burst_period_sec * 1000.0
        ));
    }
    // stage 2
    a.modulation = classify(&xc, fs2, ch.bw99_hz, Some(&ch.bursts));
    for g in &a.modulation.ranked {
        a.log.push(format!(
            "2 modulation: {}{} {:.0} % - {}",
            g.modulation.name(),
            if g.order > 0 {
                format!("-{}", g.order)
            } else {
                String::new()
            },
            g.confidence * 100.0,
            g.why
        ));
    }
    if a.modulation.ranked.is_empty() {
        a.log.push("2 modulation: no family fits well".into());
    }
    let mut cands: Vec<(Mod, usize)> = Vec::new();
    if o.force_mod != Mod::Unknown {
        let ord = if o.force_order > 0 {
            o.force_order
        } else if o.force_mod == Mod::Qam {
            16
        } else {
            2
        };
        cands.push((o.force_mod, ord));
    } else {
        for g in &a.modulation.ranked {
            if cands.len() < 4 && g.confidence >= 0.05 && g.modulation != Mod::Ofdm {
                cands.push((g.modulation, g.order.max(2)));
            }
        }
        if cands.is_empty() {
            cands = vec![
                (Mod::Fsk, 2),
                (Mod::Ook, 2),
                (Mod::Psk, 2),
                (Mod::Psk, 4),
                (Mod::Psk, 8),
            ];
        }
    }
    let mut best = Attempt {
        score: -1.0,
        ..Default::default()
    };
    for (m, ord) in cands {
        let t = attempt(&xc, fs2, &ch, m, ord, o);
        if t.score > best.score {
            best = t;
        }
    }
    a.used_mod = best.modulation;
    a.used_order = if matches!(best.modulation, Mod::Msk | Mod::Gmsk) {
        2
    } else {
        best.order
    };
    a.rate = best.rate.clone();
    a.modulation.mod_index = best.mod_index;
    if best.spacing_hz > 0.0 {
        a.modulation.tone_spacing_hz = best.spacing_hz;
        a.modulation.deviation_hz = best.dev_hz;
    }
    a.log.push(format!(
        "3 symbol rate: {:.2} Bd (confidence {:.0} %), using {}-{}",
        a.rate.baud,
        a.rate.confidence * 100.0,
        a.used_mod.name(),
        a.used_order
    ));
    a.log.append(&mut best.log);
    if best.modulation.is_fsk() {
        a.log.push(format!(
            "  deviation {:.0} Hz, tone spacing {:.0} Hz, modulation index {:.2}",
            a.modulation.deviation_hz, a.modulation.tone_spacing_hz, a.modulation.mod_index
        ));
    }
    a.symbols = best.sym;
    a.raw_bits = best.raw;
    a.line_codes = best.down.ranked;
    a.line = best.down.line;
    a.bits = best.down.bits;
    a.frame = best.down.frame;
    a.checks = best.down.checks;
    {
        let (mut evm, mut n) = (0.0, 0usize);
        for s in &a.symbols {
            evm += s.evm * s.sym.len() as f64;
            n += s.sym.len();
        }
        if n > 0 {
            a.log.push(format!(
                "  {n} symbols, EVM {:.0} %",
                evm / n as f64 * 100.0
            ));
        }
    }
    let sc = a
        .line
        .scrambler
        .map(|k| format!(", descrambler {}", SCRAMBLERS[k].name))
        .unwrap_or_default();
    let lname = if a.used_mod == Mod::Psk && a.line.code == LineCode::Nrzi {
        "differential"
    } else {
        a.line.code.name()
    };
    a.log.push(format!(
        "4 line code: {lname}{sc}{}",
        if a.line.inverted { ", inverted" } else { "" }
    ));
    if !a.frame.sync_candidates.is_empty() {
        a.log.push(format!(
            "5 frames: preamble {} bits, sync {} ({} bits, {} hits), {} frames of {} bits{}",
            a.frame.preamble_bits,
            bits_to_hex(&a.frame.sync.pattern),
            a.frame.sync.pattern.len(),
            a.frame.sync.hits,
            a.frame.frames.len(),
            a.frame.frame_bits,
            if a.frame.variable_length {
                " (variable length)"
            } else {
                ""
            }
        ));
    } else {
        a.log.push("5 frames: no sync word found".into());
    }
    if let Some(h) = a.checks.first() {
        a.log.push(format!(
            "  checksum {} over bits {}{}..{}, {} first{}, {} of {} frames",
            h.algo().name,
            if h.covers_sync { "sync+" } else { "" },
            h.cover_start,
            if h.length_from_end { 0 } else { h.cover_end },
            if h.lsb_first { "LSB" } else { "MSB" },
            if h.little_endian {
                ", stored little-endian"
            } else {
                ""
            },
            h.matched,
            h.tested
        ));
    } else if !a.frame.frames.is_empty() {
        a.log.push("  no checksum from the catalogue fits".into());
    }
    // a repeating chip code in a continuous stream: spread spectrum
    if a.bits.len() == 1 && a.bits[0].len() > 4096 {
        let r = bit_autocorr(&a.bits[0], 1100);
        for l in [11usize, 13, 15, 31, 63, 127, 255, 511, 1023] {
            if l < r.len() && r[l].abs() > 0.7 {
                a.modulation.spread_hint = true;
                a.log.push(format!(
                    "  the chips repeat every {l}: a spreading code (DSSS)?"
                ));
                break;
            }
        }
    }
    a.fields = suggest_fields(&a.frame.frames, &a.checks);
    a.columns = column_stats(&a.frame.frames);
    a.log
        .push(format!("6 fields: {} suggested", a.fields.len()));
    a
}

/// Stages 4-6 from bits that are known already (one stream per burst).
pub fn analyse_bits(streams: &[Bits], baud: f64) -> Analysis {
    let mut a = Analysis {
        raw_bits: streams.to_vec(),
        ..Default::default()
    };
    a.rate.baud = baud;
    let d = downstream(streams);
    a.line_codes = d.ranked;
    a.line = d.line;
    a.bits = d.bits;
    a.frame = d.frame;
    a.checks = d.checks;
    a.fields = suggest_fields(&a.frame.frames, &a.checks);
    a.columns = column_stats(&a.frame.frames);
    a.log.push(format!("4 line code: {}", a.line.code.name()));
    a.log.push(format!(
        "5 frames: {}, sync {}",
        a.frame.frames.len(),
        bits_to_hex(&a.frame.sync.pattern)
    ));
    a
}

/// Stages 4-6 again with another line code, descrambler or polarity.
pub fn apply_line_code(a: &mut Analysis, g: &LineCodeGuess) {
    let mut d = Down {
        line: *g,
        ..Default::default()
    };
    d.bits = a.raw_bits.iter().map(|r| apply_line_guess(r, g)).collect();
    d.frame = find_frames(&d.bits);
    if let Some(k) = additive(g.scrambler) {
        for b in d.frame.frames.iter_mut() {
            *b = descramble(b, &SCRAMBLERS[k], u32::MAX);
        }
    }
    d.checks = find_checksums(&d.frame.frames, &d.frame.sync.pattern, 5);
    drop_artifacts(&mut d.checks, g);
    trim_to_checksum(&mut d.frame, &d.checks);
    normalise_polarity(&mut d);
    a.line = d.line;
    a.bits = d.bits;
    a.frame = d.frame;
    a.checks = d.checks;
    a.fields = suggest_fields(&a.frame.frames, &a.checks);
    a.columns = column_stats(&a.frame.frames);
}

/// Stages 5-6 again after the user changed the sync word or frame length.
pub fn reframe(a: &mut Analysis, sync: &[u8], frame_bits: usize) {
    let sc = SyncCandidate {
        pattern: sync.to_vec(),
        ..Default::default()
    };
    let mut f = frames_for(&a.bits, &sc, frame_bits);
    f.preamble_bits = a.frame.preamble_bits;
    f.sync_candidates = a.frame.sync_candidates.clone();
    if let Some(k) = additive(a.line.scrambler) {
        for b in f.frames.iter_mut() {
            *b = descramble(b, &SCRAMBLERS[k], u32::MAX);
        }
    }
    a.frame = f;
    a.checks = find_checksums(&a.frame.frames, sync, 5);
    trim_to_checksum(&mut a.frame, &a.checks);
    a.fields = suggest_fields(&a.frame.frames, &a.checks);
    a.columns = column_stats(&a.frame.frames);
}
