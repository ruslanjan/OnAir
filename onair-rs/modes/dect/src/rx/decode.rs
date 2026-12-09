// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decoding of a burst, the A-field and the decodes.

use super::*;

impl DectReceiver {
    pub(super) fn decode_dir(&mut self, cd: Cand, from_base: bool) -> bool {
        let known = if from_base { SYNC_RFP } else { SYNC_PP };
        let kbit = |k: i64| (known >> (SYNC_BITS - 1 - k)) & 1 != 0;
        struct Ph {
            c: i64,
            eye: f64,
            m1: f64,
            m0: f64,
            errs: u32,
        }
        let end = self.base + self.fb.len() as i64;
        let mut ph = Vec::with_capacity((2 * SEARCH + 1) as usize);
        // the sync correlation is flat near its peak (Gaussian filtering): try the offsets around it too
        for d in -SEARCH..=SEARCH {
            let c = cd.at + d;
            if c - (SYNC_BITS - 1) * SPS < self.base || c + NEED - 8 > end {
                continue;
            }
            let (mut m1, mut m0, mut n1, mut n0) = (0f64, 0f64, 0, 0);
            for k in 0..SYNC_BITS {
                let v = f64::from(self.at(c - (SYNC_BITS - 1 - k) * SPS));
                if kbit(k) {
                    m1 += v;
                    n1 += 1;
                } else {
                    m0 += v;
                    n0 += 1;
                }
            }
            m1 /= f64::from(n1);
            m0 /= f64::from(n0);
            let thr = (m1 + m0) / 2.0;
            let errs = (0..SYNC_BITS)
                .filter(|&k| (f64::from(self.at(c - (SYNC_BITS - 1 - k) * SPS)) > thr) != kbit(k))
                .count() as u32;
            ph.push(Ph {
                c,
                eye: m1 - m0,
                m1,
                m0,
                errs,
            });
        }
        if ph.is_empty() {
            return false;
        }
        ph.sort_by(|a, b| b.eye.total_cmp(&a.eye));
        let best_errs = ph.iter().map(|p| p.errs).min().unwrap_or(99);
        for p in &ph {
            // the S-field at this alignment must be the pattern too (a CRC alone passes by chance 1 in 30000)
            if p.errs > 3 {
                continue;
            }
            let thr = (p.m1 + p.m0) / 2.0;
            let mut raw = 0u64;
            for j in 0..64 {
                raw = (raw << 1) | u64::from(f64::from(self.at(p.c + (j + 1) * SPS)) > thr);
            }
            let a = parse_afield(raw);
            if !a.crc_ok {
                continue;
            }
            // levels and noise from the 96 known bits (S-field and A-field: their values are now certain)
            let bit_at = |k: i64| {
                if k < SYNC_BITS {
                    kbit(k)
                } else {
                    (raw >> (63 - (k - SYNC_BITS))) & 1 != 0
                }
            };
            let n = SYNC_BITS + 64;
            let (mut h1, mut h0, mut c1, mut c0) = (0f64, 0f64, 0u32, 0u32);
            for k in 0..n {
                let v = f64::from(self.at(p.c - (SYNC_BITS - 1 - k) * SPS));
                if bit_at(k) {
                    h1 += v;
                    c1 += 1;
                } else {
                    h0 += v;
                    c0 += 1;
                }
            }
            h1 /= f64::from(c1.max(1));
            h0 /= f64::from(c0.max(1));
            let mut var = 0f64;
            for k in 0..n {
                let v = f64::from(self.at(p.c - (SYNC_BITS - 1 - k) * SPS));
                let e = v - if bit_at(k) { h1 } else { h0 };
                var += e * e;
            }
            var /= n as f64;
            let p_end = p.c + 65 * SPS;
            self.skip_until_pkt = p_end;
            let lo = (p.c - SYNC_BITS * SPS).max(self.base);
            let hi = p_end.min(end);
            let (mut pw, mut np) = (0f64, 0u32);
            for k in lo..hi {
                pw += f64::from(self.pb[(k - self.base) as usize]);
                np += 1;
            }
            let rssi = (10.0 * (pw / f64::from(np.max(1)) + 1e-20).log10()) as f32;
            let dev = (h1 - h0) / 2.0;
            let snr = if var > 0.0 {
                10.0 * (dev * dev / var).log10()
            } else {
                40.0
            };
            let first = self.stats.blocks_ok == 0;
            self.stats.snr_db = if first {
                snr
            } else {
                0.8 * self.stats.snr_db + 0.2 * snr
            };
            self.thr_avg = if first {
                thr
            } else {
                0.9 * self.thr_avg + 0.1 * thr
            };
            self.stats.cfo_hz = self.thr_avg;
            let sec = (p.c - SYNC_BITS * SPS) as f64 / OUT_RATE;
            self.accept(a, from_base, rssi, sec);
            return true;
        }
        // no alignment gave a good CRC: a sync-like pattern in noise, or a damaged burst
        if best_errs <= 1 {
            if from_base {
                self.stats.base_bursts += 1;
            } else {
                self.stats.handset_bursts += 1;
            }
            self.stats.blocks_bad += 1;
            return true;
        }
        false
    }

    pub(super) fn accept(&mut self, a: AField, from_base: bool, rssi: f32, sec: f64) {
        let st = &mut self.stats;
        st.blocks_ok += 1;
        if from_base {
            st.base_bursts += 1;
        } else {
            st.handset_bursts += 1;
        }
        if a.crc_inverted {
            st.crc_inverted += 1;
        } else {
            st.crc_plain += 1;
        }
        self.last_good = self.sig_sec();
        self.log.push_front(LogEntry {
            sec,
            from_base,
            ta: a.ta,
            tail: a.tail,
            rssi,
        });
        self.log.truncate(LOG_MAX);
        let frame_ph = sec.rem_euclid(FRAME_SEC);
        let mut bi = None;
        let mut new_base = false;
        if from_base {
            if a.ta == TA_NT || a.ta == TA_NT_CL {
                let r = rfpi_of(a.tail);
                bi = self.bases.iter().position(|b| b.rfpi.value == r.value);
                if bi.is_none() {
                    if self.bases.len() >= BASE_MAX {
                        // the C++ dropped the newest entry; drop the one heard longest ago
                        if let Some(old) = (0..self.bases.len()).min_by(|&x, &y| {
                            self.bases[x].last_sec.total_cmp(&self.bases[y].last_sec)
                        }) {
                            self.bases.remove(old);
                        }
                    }
                    self.bases.push(BaseInfo {
                        rfpi: r,
                        slots_mask: 0,
                        rssi,
                        frames: 0,
                        nt_seen: 0,
                        qt_seen: 0,
                        qt_last: None,
                        first_sec: sec,
                        last_sec: sec,
                        phase: Some(frame_ph),
                    });
                    bi = Some(self.bases.len() - 1);
                    new_base = true;
                    log::info!("DECT: new base station {}", hex40(r.value));
                }
                if let Some(i) = bi {
                    self.bases[i].nt_seen += 1;
                    self.bases[i].phase = Some(frame_ph);
                }
            } else {
                // the other tails belong to the base station that sends in this slot of the frame
                bi = self.bases.iter().position(|b| {
                    b.phase.is_some_and(|p| {
                        let d = (frame_ph - p).abs();
                        d.min(FRAME_SEC - d) < 150e-6
                    })
                });
                if let Some(i) = bi.filter(|_| a.ta == TA_QT) {
                    self.bases[i].qt_seen += 1;
                    self.bases[i].qt_last = Some(a.tail);
                }
            }
        }
        let mut slot = None;
        if let Some(i) = bi {
            let b = &mut self.bases[i];
            b.frames += 1;
            b.rssi = rssi;
            b.last_sec = sec;
            let slot_len = FRAME_SEC / SLOTS as f64;
            let rel =
                ((sec - b.first_sec).max(0.0) + slot_len * 0.5).rem_euclid(FRAME_SEC) / slot_len;
            let s = (rel as usize) % SLOTS;
            b.slots_mask |= 1 << s;
            slot = Some(s);
        }
        self.emit(a, from_base, rssi, sec, bi, slot, new_base);
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn emit(
        &mut self,
        a: AField,
        from_base: bool,
        rssi: f32,
        sec: f64,
        bi: Option<usize>,
        slot: Option<usize>,
        new_base: bool,
    ) {
        let key = (
            a.tail | (u64::from(a.ta) << 40) | (u64::from(from_base) << 43),
            bi.map(|i| self.bases[i].rfpi.value),
        );
        if self
            .seen
            .get(&key)
            .is_some_and(|&t| sec >= t && sec - t < REPEAT_SEC)
        {
            return;
        }
        if self.seen.len() >= DEDUP_MAX {
            self.seen.retain(|_, t| sec - *t < REPEAT_SEC);
            if self.seen.len() >= DEDUP_MAX {
                self.seen.clear();
            }
        }
        self.seen.insert(key, sec);
        let who = if from_base { "base" } else { "handset" };
        let mut summary = format!("{who} {}: {}", tail_name(a.ta), hex40(a.tail));
        let mut d = Decode::new(ID, "")
            .field("from", who)
            .field("tail type", tail_name(a.ta))
            .field("tail", hex40(a.tail))
            .field("q1", a.q1)
            .field("ba", a.ba)
            .field("q2", a.q2)
            .field(
                "crc",
                if a.crc_inverted {
                    "complemented"
                } else {
                    "plain"
                },
            )
            .field("dBFS", format!("{rssi:.1}"))
            .field("time s", format!("{sec:.6}"));
        if from_base && (a.ta == TA_NT || a.ta == TA_NT_CL) {
            let r = rfpi_of(a.tail);
            summary = format!(
                "{}base station RFPI {} (class {}{})",
                if new_base { "new " } else { "" },
                hex40(r.value),
                arc_name(r.arc),
                r.emc
                    .map_or(String::new(), |e| format!(", manufacturer code {e}"))
            );
            d = d
                .field("rfpi", hex40(r.value))
                .field("access rights class", arc_name(r.arc));
            if let (Some(emc), Some(fpn), Some(rpn)) = (r.emc, r.fpn, r.rpn) {
                d = d.field("emc", emc).field("fpn", fpn).field("rpn", rpn);
            }
        } else if let Some(i) = bi {
            let r = hex40(self.bases[i].rfpi.value);
            summary.push_str(&format!(" (base {r})"));
            d = d.field("base rfpi", r);
        }
        if let Some(s) = slot {
            d = d.field("slot", s);
        }
        if let Some((b, n)) = self.band {
            d = d.field(
                "carrier",
                format!("{n} ({:.3} MHz, {})", self.channel_mhz, BANDS[b].name),
            );
        }
        d.summary = summary;
        self.pending.push(d);
    }
}
