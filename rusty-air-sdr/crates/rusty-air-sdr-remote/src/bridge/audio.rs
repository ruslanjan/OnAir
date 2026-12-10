// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// `GET /api/v1/modes`: every mode with its number (`family`).
pub fn modes_json() -> String {
    let items: Vec<String> = rusty_air_sdr_modes::registry::all()
        .iter()
        .enumerate()
        .map(|(i, d)| {
            format!(
                "{{\"family\":{i},\"id\":{},\"name\":{},\"sub\":null,\"group\":{},\"defaultMhz\":{}}}",
                json_string(d.info.id.0),
                json_string(d.info.name),
                json_string(d.info.group),
                json_num(d.info.default_frequency / 1e6)
            )
        })
        .collect();
    format!("[{}]", items.join(","))
}

/// The number of a mode in `/modes`.
pub fn mode_number(m: ModeId) -> Option<usize> {
    rusty_air_sdr_modes::registry::all()
        .iter()
        .position(|d| d.info.id == m)
}

/// A mode by id, name (any case) or number.
pub fn mode_by_key(key: &str) -> Option<&'static rusty_air_sdr_core::ModeDef> {
    let key = key.trim();
    if !key.is_empty()
        && key.bytes().all(|b| b.is_ascii_digit())
        && let Ok(n) = key.parse::<usize>()
    {
        return rusty_air_sdr_modes::registry::all().get(n);
    }
    rusty_air_sdr_modes::registry::lookup(key)
}

/// The strongest bin of each group, so narrow carriers survive.
pub fn decimate_max(s: &[f32], max_bins: usize) -> Vec<f32> {
    let n = s.len();
    if n == 0 {
        return Vec::new();
    }
    let out = n.min(max_bins.max(16));
    let grp = n.div_ceil(out);
    s.chunks(grp)
        .map(|c| c.iter().copied().fold(f32::MIN, f32::max))
        .collect()
}

/// See [`Bridge::spectrum_binary`].
pub fn spectrum_bytes(db: &[f32], bins: usize, seq: u64, center: f64, rate: f64) -> Vec<u8> {
    let v = decimate_max(db, bins.min(db.len()));
    let (floor, top) = (-120f32, 0f32);
    let mut f = Vec::with_capacity(21 + v.len());
    f.push(1u8);
    f.extend_from_slice(&(seq as u32).to_le_bytes());
    for x in [center as f32, rate as f32, floor, top] {
        f.extend_from_slice(&x.to_le_bytes());
    }
    for d in v {
        let x = if d.is_finite() {
            ((d - floor) / (top - floor)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        f.push((x * 255.0).round() as u8);
    }
    f
}

impl AudioHub {
    /// A new listener at `rate` (8000 to 48000 Hz); None when there are too many.
    pub fn open(&self, rate: u32) -> Option<u64> {
        let mut ls = lock(&self.ls);
        if ls.len() >= MAX_AUDIO_LISTENERS {
            return None;
        }
        let id = self.next.fetch_add(1, Ordering::Relaxed) + 1;
        ls.push(Listener {
            id,
            rate: rate.clamp(8000, 48000),
            phase: 0.0,
            last: 0.0,
            ring: VecDeque::new(),
            alive: true,
        });
        Some(id)
    }

    pub fn close(&self, id: u64) {
        lock(&self.ls).retain(|l| l.id != id);
    }

    /// The samples that wait (little-endian i16 bytes). None when the listener is gone.
    pub fn read(&self, id: u64) -> Option<Vec<u8>> {
        let mut ls = lock(&self.ls);
        let l = ls.iter_mut().find(|l| l.id == id)?;
        if !l.alive {
            return None;
        }
        let mut b = Vec::with_capacity(l.ring.len() * 2);
        for s in l.ring.drain(..) {
            b.extend_from_slice(&s.to_le_bytes());
        }
        Some(b)
    }

    pub fn listeners(&self) -> usize {
        lock(&self.ls).len()
    }

    /// Add a block of the receiver's audio. Never waits: a busy hub drops it.
    pub fn push(&self, a: &AudioBlock) {
        let Ok(mut ls) = self.ls.try_lock() else {
            return;
        };
        if ls.is_empty() || a.rate == 0 || a.channels == 0 {
            return;
        }
        let ch = usize::from(a.channels);
        let mono: Vec<f32> = a
            .samples
            .chunks(ch)
            .map(|c| {
                let v = c.iter().sum::<f32>() / ch as f32;
                if v.is_finite() { v } else { 0.0 }
            })
            .collect();
        for l in ls.iter_mut() {
            let step = f64::from(a.rate) / f64::from(l.rate);
            // linear interpolation between the last sample and this block
            let n = mono.len() as f64;
            while l.phase < n {
                let i = l.phase.floor();
                let fr = (l.phase - i) as f32;
                let prev = if i < 1.0 {
                    l.last
                } else {
                    mono[i as usize - 1]
                };
                let cur = mono[i as usize];
                let v = prev + (cur - prev) * fr;
                l.ring
                    .push_back((v.clamp(-1.0, 1.0) * 32767.0).round() as i16);
                l.phase += step;
            }
            l.phase -= n;
            if let Some(&x) = mono.last() {
                l.last = x;
            }
            let cap = l.rate as usize;
            while l.ring.len() > cap {
                l.ring.pop_front();
            }
        }
    }
}

impl Tap for AudioTap {
    fn name(&self) -> &str {
        "net-audio"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if let TapEvent::Audio(a) = ev {
            self.0.push(a);
        }
    }
}
