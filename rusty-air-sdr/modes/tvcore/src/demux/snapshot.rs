// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TsDemux {
    pub(super) fn psip_eit(&mut self, s: &[u8]) {
        let mut ev = Vec::new();
        if !psip::parse_eit(s, &mut self.psip, &mut ev) {
            return;
        }
        for e in ev {
            let Some(&prog) = self.psip.source_to_program.get(&e.source_id) else {
                continue;
            };
            if !self.epg.contains_key(&prog) && self.epg.len() >= MAX_SERVICES {
                continue;
            }
            let etm = (e.source_id as u32) << 16 | (e.event_id as u32) << 2 | 2;
            let table = self.epg.entry(prog).or_default();
            let mut n = EpgEvent {
                event_id: e.event_id,
                start: e.start,
                duration: e.duration,
                genre: -1,
                title: e.title,
                ..Default::default()
            };
            if let Some(old) = table.get(&e.event_id) {
                n.extended = old.extended.clone();
            }
            if let Some(t) = self.psip.ett.get(&etm) {
                n.extended = t.clone();
            }
            if table.get(&e.event_id) != Some(&n) {
                table.insert(e.event_id, n);
                self.generation += 1;
            }
            bound_events(table);
        }
    }

    pub(super) fn psip_ett(&mut self, s: &[u8]) {
        let Some((id, t)) = psip::parse_ett(s, &mut self.psip) else {
            return;
        };
        if id & 3 != 2 {
            return; // not an event ETM
        }
        let src = (id >> 16) as u16;
        let evn = ((id >> 2) & 0x3FFF) as u16;
        let Some(&prog) = self.psip.source_to_program.get(&src) else {
            return;
        };
        if let Some(e) = self.epg.get_mut(&prog).and_then(|m| m.get_mut(&evn))
            && e.extended != t
        {
            e.extended = t;
            self.generation += 1;
        }
    }

    /// The guide per service id, sorted by start time.
    pub fn epg(&self) -> BTreeMap<u16, Vec<EpgEvent>> {
        self.epg
            .iter()
            .map(|(k, m)| {
                let mut v: Vec<EpgEvent> = m.values().cloned().collect();
                v.sort_by_key(|e| e.start);
                (*k, v)
            })
            .collect()
    }

    /// The guide of one service, sorted by start time.
    pub fn epg_of(&self, sid: u16) -> Vec<EpgEvent> {
        let mut v: Vec<EpgEvent> = self
            .epg
            .get(&sid)
            .map(|m| m.values().cloned().collect())
            .unwrap_or_default();
        v.sort_by_key(|e| e.start);
        v
    }

    /// The guide came from ATSC PSIP.
    pub fn epg_is_psip(&self) -> bool {
        self.psip.eit > 0
    }

    /// A copy of the service list and the statistics.
    pub fn snapshot(&self) -> TsSnapshot {
        let mut sn = TsSnapshot {
            network_name: self.network.clone(),
            utc: self.utc.clone(),
            utc_now: if self.tdt_unix != 0 {
                self.tdt_unix + (self.stream_clock - self.tdt_at) as i64
            } else {
                0
            },
            onid: self.onid,
            tsid: self.tsid.unwrap_or(0),
            total_packets: self.total,
            null_packets: self.nulls,
            tei_packets: self.tei,
            cc_errors: self.cc_err,
            mux_kbps: self.mux_kbps,
            ..Default::default()
        };
        // A declared PID that carries next to nothing while its inverse (XOR 0x1FFF) carries a stream is read as the
        // inverse (DPRK DVB-T2 sends every PMT PID inverted).
        let declared: BTreeSet<u16> = self
            .services
            .values()
            .flat_map(|s| s.streams.iter().map(|t| t.pid))
            .collect();
        let packets_on = |pid: u16| self.pids.get(&pid).map_or(0, |p| p.packets);
        let inverse = |pid: u16| -> Option<u16> {
            let inv = pid ^ 0x1FFF;
            if !(0x20..0x1FFF).contains(&pid)
                || !(0x20..0x1FFF).contains(&inv)
                || declared.contains(&inv)
            {
                return None;
            }
            let (have, there) = (packets_on(pid), packets_on(inv));
            (there >= 16 && have * 20 < there).then_some(inv)
        };
        let mut label: BTreeMap<u16, String> = BTreeMap::new();
        for sv in self.services.values() {
            let mut sv = sv.clone();
            if let Some(inv) = inverse(sv.pcr_pid) {
                sv.pcr_pid = inv;
            }
            let (mut scr, mut clr) = (0u64, 0u64);
            let name = sv.display_name();
            for st in &mut sv.streams {
                if let Some(inv) = inverse(st.pid) {
                    st.declared_pid = Some(st.pid);
                    st.pid = inv;
                }
                if let Some(p) = self.pids.get(&st.pid) {
                    st.kbps = p.kbps;
                    st.scrambled = p.scrambled;
                    if matches!(st.kind, StreamKind::Audio | StreamKind::Video) {
                        scr += p.scr_win as u64;
                        clr += p.clr_win as u64;
                    }
                }
                label.insert(
                    st.pid,
                    format!("{name} {} ({})", st.kind.as_str(), st.codec),
                );
            }
            sv.scrambled = scr > clr;
            label.insert(sv.pmt_pid, format!("PMT {}", sv.display_name()));
            if sv.pmt_pid != 0 || sv.have_sdt || sv.have_pmt {
                sn.services.push(sv);
            }
        }
        sn.services
            .sort_by_key(|s| (if s.lcn == 0 { u32::MAX } else { s.lcn as u32 }, s.id));
        for (p, l) in [
            (0, "PAT"),
            (1, "CAT"),
            (0x10, "NIT"),
            (0x11, "SDT/BAT"),
            (0x12, "EIT"),
            (0x14, "TDT/TOT"),
            (0x1FFB, "PSIP"),
            (NULL_PID, "null"),
        ] {
            label.insert(p, l.to_owned());
        }
        for &p in self.psip.eit_pids.iter().chain(self.psip.ett_pids.iter()) {
            label.entry(p).or_insert_with(|| "PSIP EIT/ETT".to_owned());
        }
        sn.pids = self
            .pids
            .iter()
            .map(|(&pid, p)| TsPidInfo {
                pid,
                packets: p.packets,
                cc_errors: p.cc_errors,
                tei: p.tei,
                kbps: p.kbps,
                scrambled: p.scrambled,
                label: label.get(&pid).cloned().unwrap_or_default(),
            })
            .collect();
        sn
    }
}
