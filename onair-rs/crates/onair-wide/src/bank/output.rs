// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The width a receiver needs clean: its marked band, but at least 80 % of
/// its input rate (many receivers look at more than the marker shows, for
/// example AIS with two channels 50 kHz apart).
pub fn need_bw(info: &ModeInfo) -> f64 {
    info.bandwidth.abs().max(0.8 * info.sample_rate)
}

/// Keep and pass on what one receiver block gave.
pub(super) fn take_output(
    c: &mut Chan,
    o: &mut RxOutput,
    out: Option<&dyn DecodeOut>,
    dropped: &mut u64,
) {
    let label = c.spec.label();
    for d in o.decodes.drain(..) {
        c.decodes += 1;
        c.recent.push_back((d.time, d.summary.clone()));
        while c.recent.len() > RECENT_DECODES {
            c.recent.pop_front();
        }
        let d = d
            .field(FIELD_CHANNEL, &label)
            .field(FIELD_FREQ, format!("{:.0}", c.spec.freq_hz));
        if !out.is_some_and(|o| o.send(d)) {
            *dropped += 1;
        }
    }
    for t in o.text.drain(..) {
        c.text.push_str(&t.text);
    }
    if c.text.len() > MAX_TEXT {
        let mut cut = c.text.len() - MAX_TEXT;
        while !c.text.is_char_boundary(cut) {
            cut += 1;
        }
        c.text.drain(..cut);
    }
    for t in o.tables.drain(..) {
        if let Some(old) = c.tables.iter_mut().find(|x| x.key == t.key) {
            *old = Arc::new(t);
        } else {
            if c.tables.len() >= MAX_TABLES {
                c.tables.remove(0);
            }
            c.tables.push(Arc::new(t));
        }
    }
    if let Some(img) = o.images.drain(..).rfind(|i| i.is_valid()) {
        c.image = Some(Arc::new(img));
    }
}
