// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TsDemux {
    pub fn new() -> Self {
        TsDemux {
            encoding: Encoding::Dvb,
            pids: BTreeMap::new(),
            sec: BTreeMap::new(),
            services: BTreeMap::new(),
            pmt_to_service: BTreeMap::new(),
            epg: BTreeMap::new(),
            psip: PsipState::default(),
            tdt_unix: 0,
            stream_clock: 0.0,
            tdt_at: 0.0,
            network: String::new(),
            utc: String::new(),
            onid: 0,
            tsid: None,
            total: 0,
            nulls: 0,
            tei: 0,
            cc_err: 0,
            total_win: 0,
            mux_kbps: 0.0,
            generation: 0,
        }
    }

    /// The character table of text fields without a prefix (GB 2312 for DTMB, ...).
    pub fn set_text_encoding(&mut self, e: Encoding) {
        self.encoding = e;
    }

    pub fn reset(&mut self) {
        let e = self.encoding;
        *self = TsDemux::new();
        self.encoding = e;
    }

    /// Changes when the service list or the guide changes.
    pub fn generation(&self) -> u64 {
        self.generation
    }

    /// The ATSC PSIP state (MGT, sources, time).
    pub fn psip(&self) -> &PsipState {
        &self.psip
    }

    /// Stream time passed: bit rates are updated.
    pub fn advance(&mut self, dt: f64) {
        if !(dt > 0.0 && dt.is_finite()) {
            return;
        }
        self.stream_clock += dt;
        let a = 0.35;
        for st in self.pids.values_mut() {
            let k = st.bytes_win as f64 * 8.0 / dt / 1000.0;
            st.kbps = st.kbps * (1.0 - a) + k * a;
            st.bytes_win = 0;
        }
        self.mux_kbps =
            self.mux_kbps * (1.0 - a) + (self.total_win as f64 * 188.0 * 8.0 / dt / 1000.0) * a;
        self.total_win = 0;
    }

    pub(super) fn note_ids(&mut self, tsid: u16, onid: u16) {
        let other_ts = self.tsid.is_some_and(|t| t != tsid);
        let other_net = onid > 0 && self.onid > 0 && onid != self.onid;
        if other_ts || other_net {
            // another multiplex on the same input: the services of the old one go
            self.psip = PsipState::default();
            self.services.clear();
            self.pmt_to_service.clear();
            self.epg.clear();
            self.network.clear();
            self.generation += 1;
        }
        self.tsid = Some(tsid);
        if onid > 0 {
            self.onid = onid;
        }
    }

    pub(super) fn service(&mut self, id: u16) -> Option<&mut TsService> {
        if !self.services.contains_key(&id) && self.services.len() >= MAX_SERVICES {
            return None;
        }
        let sv = self.services.entry(id).or_default();
        sv.id = id;
        Some(sv)
    }

    pub(super) fn is_psi_pid(&self, pid: u16) -> bool {
        matches!(
            pid,
            0 | 1 | 0x10 | 0x11 | 0x12 | 0x14 | 0x1FFB | 0x1FC8..=0x1FCF
        ) || self.pmt_to_service.contains_key(&pid)
            || self.psip.eit_pids.contains(&pid)
            || self.psip.ett_pids.contains(&pid)
    }

    pub(super) fn drain_sections(&mut self, pid: u16) {
        loop {
            let Some(sb) = self.sec.get_mut(&pid) else {
                return;
            };
            if sb.data.len() < 3 {
                return;
            }
            if sb.data[0] == 0xFF {
                sb.data.clear();
                return;
            }
            let sl = (((sb.data[1] & 0x0F) as usize) << 8) | sb.data[2] as usize;
            if sb.data.len() < sl + 3 {
                return;
            }
            let s: Vec<u8> = sb.data.drain(..sl + 3).collect();
            self.section(pid, &s);
        }
    }

    pub(super) fn section(&mut self, pid: u16, s: &[u8]) {
        if s.len() < 8 {
            return;
        }
        let tid = s[0];
        // every table here carries a CRC_32 except the TDT (decided by the table id, not the syntax bit)
        if tid != 0x70 && mpeg_crc32(s) != 0 {
            return;
        }
        match tid {
            0x00 => self.parse_pat(s),
            0x02 => self.parse_pmt(pid, s),
            0x42 => self.parse_sdt(s),
            0x40 => self.parse_nit(s),
            0x4E | 0x50..=0x5F => self.parse_eit(s),
            0x70 | 0x73 => self.parse_tdt(s),
            0xC8 | 0xC9 if pid == 0x1FFB => {
                self.parse_tvct(s);
                psip::parse_vct_sources(s, &mut self.psip);
            }
            0xC7 if pid == 0x1FFB => {
                psip::parse_mgt(s, &mut self.psip);
            }
            0xCD if pid == 0x1FFB => {
                if psip::parse_stt(s, &mut self.psip) && self.tdt_unix == 0 {
                    self.tdt_unix = self.psip.system_time_utc;
                    self.tdt_at = self.stream_clock;
                }
            }
            0xCB if self.psip.eit_pids.contains(&pid) => self.psip_eit(s),
            0xCC if self.psip.ett_pids.contains(&pid) => self.psip_ett(s),
            _ => {}
        }
    }

    pub(super) fn parse_pat(&mut self, s: &[u8]) {
        let mut e = vec![si::PatEntry::default(); s.len() / 4 + 1];
        let Some((tsid, n)) = si::parse_pat(s, &mut e) else {
            return;
        };
        self.note_ids(tsid as u16, 0);
        for pe in &e[..n] {
            let (prog, pid) = (pe.prog as u16, pe.pid as u16);
            if let Some(sv) = self.service(prog) {
                if sv.pmt_pid != pid {
                    sv.pmt_pid = pid;
                    self.generation += 1;
                }
                if self.pmt_to_service.len() < MAX_SERVICES
                    || self.pmt_to_service.contains_key(&pid)
                {
                    self.pmt_to_service.insert(pid, prog);
                }
            }
        }
    }

    pub(super) fn parse_pmt(&mut self, pid: u16, s: &[u8]) {
        let mut streams = vec![si::PmtStream::default(); s.len() / 5 + 1];
        let mut subs = vec![si::PmtSub::default(); s.len() / 5 + 8];
        let Some(info) = si::parse_pmt(s, &mut streams, &mut subs) else {
            return;
        };
        let prog = info.prog as u16;
        let sid = match self.pmt_to_service.get(&pid) {
            Some(&sid) => sid,
            None => {
                // ISDB-T one-seg: a PMT at 0x1FC8..0x1FCF without a PAT builds its service from itself
                if !(0x1FC8..=0x1FCF).contains(&pid) {
                    return;
                }
                if let Some(sv) = self.service(prog)
                    && sv.pmt_pid == 0
                {
                    sv.pmt_pid = pid;
                }
                self.pmt_to_service.insert(pid, prog);
                prog
            }
        };
        if prog != sid {
            return;
        }
        let nsub = (info.n_subs as usize).min(subs.len());
        let list: Vec<TsStream> = streams[..info.n_streams as usize]
            .iter()
            .map(|ps| {
                let first = (ps.sub_first as usize).min(nsub);
                let last = (first + ps.sub_count as usize).min(nsub);
                TsStream {
                    pid: ps.pid as u16,
                    stream_type: ps.stream_type as u8,
                    kind: match ps.kind {
                        si::KIND_VIDEO => StreamKind::Video,
                        si::KIND_AUDIO => StreamKind::Audio,
                        si::KIND_SUBTITLES => StreamKind::Subtitles,
                        si::KIND_TELETEXT => StreamKind::Teletext,
                        _ => StreamKind::Data,
                    },
                    codec: String::from_utf8_lossy(&ps.codec[..ps.codec_len as usize]).into_owned(),
                    lang: if ps.has_lang != 0 {
                        lang3(&ps.lang)
                    } else {
                        String::new()
                    },
                    subs: subs[first..last]
                        .iter()
                        .map(|e| SubEntry {
                            teletext: e.teletext != 0,
                            lang: lang3(&e.lang),
                            typ: e.typ as u8,
                            page: e.page as u16,
                            anc_page: e.anc_page as u16,
                        })
                        .collect(),
                    ..Default::default()
                }
            })
            .collect();
        let Some(sv) = self.service(sid) else { return };
        let changed = !sv.have_pmt
            || sv.pcr_pid != info.pcr_pid as u16
            || sv.streams.len() != list.len()
            || sv.streams.iter().zip(&list).any(|(a, b)| {
                a.pid != b.pid || a.codec != b.codec || a.subs != b.subs || a.lang != b.lang
            });
        sv.pcr_pid = info.pcr_pid as u16;
        sv.have_pmt = true;
        sv.ca_flag |= info.ca != 0;
        if changed {
            sv.streams = list;
            self.generation += 1;
        }
    }

    pub(super) fn parse_sdt(&mut self, s: &[u8]) {
        let mut v = vec![si::SdtService::default(); s.len() / 5 + 1];
        let Some((tsid, onid, n)) = si::parse_sdt(s, &mut v) else {
            return;
        };
        self.note_ids(tsid as u16, onid as u16);
        let enc = self.encoding;
        for e in &v[..n] {
            let provider = (e.has_provider != 0).then(|| dvb_text(span(s, e.provider), enc));
            let name = (e.has_name != 0).then(|| dvb_text(span(s, e.name), enc));
            let Some(sv) = self.service(e.sid as u16) else {
                continue;
            };
            let before = (sv.name.clone(), sv.provider.clone(), sv.typ, sv.have_sdt);
            sv.have_sdt = true;
            sv.ca_flag |= e.free_ca != 0;
            if e.has_type != 0 {
                sv.typ = e.typ as u8;
            }
            if let Some(p) = provider {
                sv.provider = p;
            }
            if let Some(nm) = name {
                sv.name = nm;
            }
            if before != (sv.name.clone(), sv.provider.clone(), sv.typ, sv.have_sdt) {
                self.generation += 1;
            }
        }
    }

    pub(super) fn parse_nit(&mut self, s: &[u8]) {
        let mut lcn = vec![si::NitLcn::default(); s.len() / 4 + 1];
        let Some(info) = si::parse_nit(s, &mut lcn) else {
            return;
        };
        if info.has_name != 0 {
            self.network = dvb_text(span(s, info.name), self.encoding);
        }
        let n = (info.n_lcn as usize).min(lcn.len());
        for e in &lcn[..n] {
            if let Some(sv) = self.service(e.sid as u16)
                && sv.lcn != e.lcn as u16
            {
                sv.lcn = e.lcn as u16;
                self.generation += 1;
            }
        }
    }

    pub(super) fn parse_eit(&mut self, s: &[u8]) {
        let mut evs = vec![eit::EitEvent::default(); s.len() / 12 + 1];
        let Some(info) = eit::parse_eit(s, &mut evs) else {
            return;
        };
        let sid = info.sid as u16;
        let enc = self.encoding;
        if info.legacy != 0 {
            let nm = if info.has_name != 0 {
                dvb_text(span(s, info.now_next_name), enc)
            } else {
                String::new()
            };
            let sec = info.sec_num;
            if let Some(sv) = self.service(sid) {
                let slot = if sec == 0 { &mut sv.now } else { &mut sv.next };
                if *slot != nm {
                    *slot = nm;
                    self.generation += 1;
                }
            }
        }
        if !self.epg.contains_key(&sid) && self.epg.len() >= MAX_SERVICES {
            return;
        }
        let table = self.epg.entry(sid).or_default();
        for pe in &evs[..info.n_events as usize] {
            let mut ev = EpgEvent {
                event_id: pe.event_id as u16,
                start: pe.start,
                duration: pe.duration.max(0) as u32,
                running: pe.running as u8,
                genre: pe.genre as i8,
                lang: if pe.has_lang != 0 {
                    lang3(&pe.lang)
                } else {
                    String::new()
                },
                ..Default::default()
            };
            if pe.has_title != 0 {
                ev.title = dvb_text(span(s, pe.title), enc);
            }
            if pe.has_text != 0 {
                ev.text = dvb_text(span(s, pe.text), enc);
            }
            for k in 0..16 {
                if pe.ext_mask & (1 << k) != 0 {
                    ev.extended.push_str(&dvb_text(span(s, pe.ext[k]), enc));
                }
            }
            if let Some(old) = table.get(&ev.event_id) {
                if ev.extended.is_empty() {
                    ev.extended = old.extended.clone();
                }
                if *old == ev {
                    continue;
                }
            }
            table.insert(ev.event_id, ev);
            self.generation += 1;
        }
        bound_events(table);
    }

    pub(super) fn parse_tdt(&mut self, s: &[u8]) {
        let Some(t) = si::parse_tdt(s) else { return };
        self.utc = String::from_utf8_lossy(&t.text[..t.text_len as usize]).into_owned();
        self.tdt_unix = t.unix;
        self.tdt_at = self.stream_clock;
    }

    pub(super) fn parse_tvct(&mut self, s: &[u8]) {
        let mut ch = vec![si::Tvct::default(); s.len() / 32 + 1];
        let Some((tsid, n)) = si::parse_tvct(s, &mut ch) else {
            return;
        };
        self.note_ids(tsid as u16, 0);
        for c in &ch[..n] {
            let name = String::from_utf8_lossy(&c.name[..c.name_len as usize]).into_owned();
            let Some(sv) = self.service(c.prog as u16) else {
                continue;
            };
            let before = sv.clone();
            sv.name = name;
            sv.have_sdt = true;
            sv.lcn = (c.major * 100 + c.minor).clamp(0, 65535) as u16;
            sv.typ = match c.stype {
                2 => 0x01,
                3 => 0x02,
                _ => 0x0C,
            };
            sv.provider = format!("channel {}.{}", c.major, c.minor);
            if *sv != before {
                self.generation += 1;
            }
        }
    }
}
