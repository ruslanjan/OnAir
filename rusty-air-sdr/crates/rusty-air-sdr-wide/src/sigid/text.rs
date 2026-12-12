// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The answer in words: the summary, the headline, the report.

use super::*;

/// "4800 Bd", "1.2 kBd".
pub fn rate_text(rs: f64) -> String {
    if rs >= 1e6 {
        format!("{:.3} MBd", rs / 1e6)
    } else if rs >= 1e3 {
        format!("{:.4} kBd", rs / 1e3)
    } else {
        format!("{rs:.4} Bd")
    }
}

/// "12.5 kHz".
pub fn hz_text(hz: f64) -> String {
    if hz.abs() >= 1e6 {
        format!("{:.3} MHz", hz / 1e6)
    } else if hz.abs() >= 1e3 {
        format!("{:.3} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

pub(super) fn summary(f: &Features) -> String {
    if !f.valid {
        return f.why.clone();
    }
    let mut s = f.module.name().to_owned();
    if f.afsk_hz[0] > 0.0 {
        s += &format!(
            " with audio FSK {:.0} / {:.0} Hz",
            f.afsk_hz[0], f.afsk_hz[1]
        );
    }
    if f.sym_rate > 0.0 {
        s += &format!(", {}", rate_text(f.sym_rate));
    }
    if f.fsk_levels == 4 {
        s += &format!(", +-{:.0} / +-{:.0} Hz", f.dev_hz[2], f.dev_hz[3]);
    } else if f.fsk_levels == 2 {
        s += &format!(", +-{:.0} Hz", f.dev_hz[1]);
    }
    if f.gsm_frame > 0.0 {
        s += &format!(
            ", repeats every GSM frame (4.615 ms, {:.2}) and slot (0.577 ms, {:.2})",
            f.gsm_frame, f.gsm_slot
        );
    }
    if f.ofdm_tu_sec > 0.0 {
        s += &format!(", Tu {:.4} us", f.ofdm_tu_sec * 1e6);
    }
    s += &format!(", {} wide", hz_text(f.obw_hz));
    if f.duty >= 0.97 {
        s += ", continuous";
    } else {
        s += &format!(
            ", bursts ({:.0} % on, {:.3} ms)",
            f.duty * 100.0,
            f.burst_ms
        );
    }
    s
}

pub(super) fn headline(r: &IdResult) -> String {
    if !r.f.valid {
        return format!("{}.", r.summary);
    }
    // every answer says how sure it is: "TETRA (45 %), VDES (4 %) or DMR (2 %)"
    let names = |n: usize| {
        let v: Vec<String> = r
            .cands
            .iter()
            .take(n)
            .map(|c| format!("{} ({:.0} %)", c.name, c.confidence * 100.0))
            .collect();
        match v.split_last() {
            Some((last, rest)) if !rest.is_empty() => format!("{} or {last}", rest.join(", ")),
            _ => v.concat(),
        }
    };
    match r.verdict {
        Verdict::Likely => format!(
            "{}. Most likely {}, {:.0} % sure{}.",
            r.summary,
            r.cands[0].name,
            r.cands[0].confidence * 100.0,
            if r.cands[0].decodes.is_some_and(|n| n > 0) {
                " (its decoder reads it)"
            } else {
                ""
            }
        ),
        Verdict::Ambiguous => format!("{}. Perhaps {}.", r.summary, names(3)),
        Verdict::Unknown if r.cands.is_empty() => {
            format!("{}. Nothing in the list of signals fits.", r.summary)
        }
        Verdict::Unknown => format!("{}. Not sure; the closest: {}.", r.summary, names(2)),
    }
}

/// The result as plain text (for the clipboard and bug reports).
pub fn to_text(r: &IdResult) -> String {
    let f = &r.f;
    let mut s = format!("{}\n\n", r.headline);
    if f.valid {
        s += &format!(
            "centre {}  width 99 % {}  -3 dB {}  -20 dB {}  SNR {:.1} dB\n",
            hz_text(f.centre_hz),
            hz_text(f.obw_hz),
            hz_text(f.bw3_hz),
            hz_text(f.bw20_hz),
            f.snr_db
        );
        s += &format!(
            "envelope kurtosis {:.2}  carrier line {:.1} dB  lines x^1 x^2 x^4 x^8: {:.0} {:.0} {:.0} {:.0} dB\n",
            f.env_kurt, f.carrier_db, f.line_db[0], f.line_db[1], f.line_db[2], f.line_db[3]
        );
    }
    for c in r.cands.iter().take(8) {
        s += &format!(
            "\n{} ({:.0}, {:.0} %){}\n",
            c.name,
            c.score,
            c.confidence * 100.0,
            c.mode.map(|m| format!(" -> mode {m}")).unwrap_or_default()
        );
        for e in &c.evidence {
            s += &format!("  {e}\n");
        }
    }
    s
}
