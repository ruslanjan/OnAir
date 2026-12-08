// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The transport stream analyser: PSI/SI section reassembly and the tables (PAT, PMT, SDT, NIT, EIT present /
//! following and schedule, TDT / TOT, ATSC TVCT / CVCT, MGT, EIT, ETT, STT), per-PID statistics and the service list.
//! The section parsers are `onair_ts`; this keeps the state (port of `core/src/tv/ts.cpp`, `TsDemux`).

use crate::psip::{self, PsipState};
use crate::text::{Encoding, dvb_text};
use crate::ts::{NULL_PID, TS_PACKET, TsSink};
use onair_ts::crc::mpeg_crc32;
use onair_ts::{eit, si};
use std::collections::{BTreeMap, BTreeSet};

/// Most services kept (a corrupt stream cannot grow the list without bound).
pub const MAX_SERVICES: usize = 1024;
/// Most guide events kept per service (the oldest are dropped).
pub const MAX_EVENTS_PER_SERVICE: usize = 400;

/// What an elementary stream carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum StreamKind {
    Video,
    Audio,
    Subtitles,
    Teletext,
    #[default]
    Data,
}

impl StreamKind {
    pub fn as_str(self) -> &'static str {
        match self {
            StreamKind::Video => "video",
            StreamKind::Audio => "audio",
            StreamKind::Subtitles => "subtitles",
            StreamKind::Teletext => "teletext",
            StreamKind::Data => "data",
        }
    }
}

/// One language / page entry of a DVB subtitling (0x59) or teletext (0x56) descriptor.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SubEntry {
    pub teletext: bool,
    pub lang: String,
    /// subtitling_type, or the teletext_type (2 subtitles, 5 hearing impaired subtitles).
    pub typ: u8,
    /// DVB: composition_page_id; teletext: page 100..899.
    pub page: u16,
    /// DVB: ancillary_page_id.
    pub anc_page: u16,
}

impl SubEntry {
    /// Real subtitles (not a teletext index or schedule page).
    pub fn is_subtitle(&self) -> bool {
        !self.teletext || self.typ == 2 || self.typ == 5
    }

    /// "English - DVB subtitles (hearing impaired)".
    pub fn label(&self) -> String {
        let (t, hi) = if self.teletext {
            let t = match self.typ {
                2 | 5 => "Teletext subtitles",
                1 => "Teletext initial page",
                3 => "Teletext information",
                4 => "Teletext schedule",
                _ => "Teletext",
            };
            (format!("{t} {}", self.page), self.typ == 5)
        } else {
            (
                "DVB subtitles".to_owned(),
                (0x20..=0x24).contains(&self.typ),
            )
        };
        let l = crate::text::language_name(&self.lang);
        format!(
            "{} - {t}{}",
            if l.is_empty() { "Unknown language" } else { &l },
            if hi { " (hearing impaired)" } else { "" }
        )
    }
}

/// One elementary stream of a service.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TsStream {
    pub pid: u16,
    pub stream_type: u8,
    pub kind: StreamKind,
    /// "H.264", "MPEG-2", "AAC", "AC-3", "MPEG audio", ...
    pub codec: String,
    pub lang: String,
    pub subs: Vec<SubEntry>,
    pub kbps: f64,
    /// Most of its recent payload packets are scrambled.
    pub scrambled: bool,
    /// The PID the PMT declared when the packets come on its inverse (see the README).
    pub declared_pid: Option<u16>,
}

/// One service (programme) of the multiplex.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TsService {
    pub id: u16,
    pub name: String,
    pub provider: String,
    /// DVB service type (ATSC channels are mapped: 1 TV, 2 radio, 0x0C data).
    pub typ: u8,
    pub pmt_pid: u16,
    pub pcr_pid: u16,
    /// free_CA_mode or a CA descriptor (signalling only).
    pub ca_flag: bool,
    /// Its audio / video packets arrive scrambled.
    pub scrambled: bool,
    pub have_sdt: bool,
    pub have_pmt: bool,
    pub streams: Vec<TsStream>,
    /// EIT present / following event names.
    pub now: String,
    pub next: String,
    /// Logical channel number (ATSC: major * 100 + minor), 0 none.
    pub lcn: u16,
}

impl TsService {
    /// "TV", "radio", "data", "teletext", "other" or "?".
    pub fn type_name(&self) -> &'static str {
        match self.typ {
            0x01 | 0x11 | 0x16 | 0x17 | 0x19 | 0x1A | 0x1F | 0x20..=0x24 => "TV",
            0x02 | 0x0A => "radio",
            0x0C => "data",
            0x03 => "teletext",
            0 => "?",
            _ => "other",
        }
    }

    /// The name, or "service N".
    pub fn display_name(&self) -> String {
        if self.name.is_empty() {
            format!("service {}", self.id)
        } else {
            self.name.clone()
        }
    }

    pub fn has_av(&self) -> bool {
        self.streams
            .iter()
            .any(|s| matches!(s.kind, StreamKind::Audio | StreamKind::Video))
    }
}

/// One programme of the guide.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EpgEvent {
    pub event_id: u16,
    /// Seconds since 1970 UTC.
    pub start: i64,
    /// Seconds.
    pub duration: u32,
    /// running_status (4 = running).
    pub running: u8,
    /// First content nibble (1 movie, 2 news, 4 sport, ...), -1 unknown.
    pub genre: i8,
    pub title: String,
    pub text: String,
    pub extended: String,
    pub lang: String,
}

impl EpgEvent {
    pub fn end(&self) -> i64 {
        self.start + self.duration as i64
    }
}

/// Statistics of one PID.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TsPidInfo {
    pub pid: u16,
    pub packets: u64,
    pub cc_errors: u64,
    pub tei: u64,
    pub kbps: f64,
    pub scrambled: bool,
    pub label: String,
}

/// What the demultiplexer knows (a copy).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TsSnapshot {
    /// Sorted by logical channel number, then service id.
    pub services: Vec<TsService>,
    pub pids: Vec<TsPidInfo>,
    pub network_name: String,
    /// "YYYY-MM-DD hh:mm:ss UTC" of the last TDT / TOT.
    pub utc: String,
    /// Current UTC from the TDT (advanced with the stream), 0 until one arrived.
    pub utc_now: i64,
    pub onid: u16,
    pub tsid: u16,
    pub total_packets: u64,
    pub null_packets: u64,
    pub tei_packets: u64,
    pub cc_errors: u64,
    pub mux_kbps: f64,
}

#[derive(Default, Clone)]
struct PidState {
    scr_win: u32,
    clr_win: u32,
    packets: u64,
    bytes_win: u64,
    cc_errors: u64,
    tei: u64,
    last_cc: i32,
    kbps: f64,
    scrambled: bool,
    resync: bool,
}

#[derive(Default, Clone)]
struct SectionBuf {
    data: Vec<u8>,
    active: bool,
}

/// The demultiplexer. Feed packets through [`TsSink`], call [`TsDemux::advance`] with the stream time that passed.
pub struct TsDemux {
    encoding: Encoding,
    pids: BTreeMap<u16, PidState>,
    sec: BTreeMap<u16, SectionBuf>,
    services: BTreeMap<u16, TsService>,
    pmt_to_service: BTreeMap<u16, u16>,
    epg: BTreeMap<u16, BTreeMap<u16, EpgEvent>>,
    psip: PsipState,
    tdt_unix: i64,
    stream_clock: f64,
    tdt_at: f64,
    network: String,
    utc: String,
    onid: u16,
    tsid: Option<u16>,
    total: u64,
    nulls: u64,
    tei: u64,
    cc_err: u64,
    total_win: u64,
    mux_kbps: f64,
    /// Counts changes of the service list and the guide (a cheap "has anything changed" for the UI).
    generation: u64,
}

impl Default for TsDemux {
    fn default() -> Self {
        Self::new()
    }
}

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

    fn note_ids(&mut self, tsid: u16, onid: u16) {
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

    fn service(&mut self, id: u16) -> Option<&mut TsService> {
        if !self.services.contains_key(&id) && self.services.len() >= MAX_SERVICES {
            return None;
        }
        let sv = self.services.entry(id).or_default();
        sv.id = id;
        Some(sv)
    }

    fn is_psi_pid(&self, pid: u16) -> bool {
        matches!(
            pid,
            0 | 1 | 0x10 | 0x11 | 0x12 | 0x14 | 0x1FFB | 0x1FC8..=0x1FCF
        ) || self.pmt_to_service.contains_key(&pid)
            || self.psip.eit_pids.contains(&pid)
            || self.psip.ett_pids.contains(&pid)
    }

    fn drain_sections(&mut self, pid: u16) {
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

    fn section(&mut self, pid: u16, s: &[u8]) {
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

    fn parse_pat(&mut self, s: &[u8]) {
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

    fn parse_pmt(&mut self, pid: u16, s: &[u8]) {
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

    fn parse_sdt(&mut self, s: &[u8]) {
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

    fn parse_nit(&mut self, s: &[u8]) {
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

    fn parse_eit(&mut self, s: &[u8]) {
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

    fn parse_tdt(&mut self, s: &[u8]) {
        let Some(t) = si::parse_tdt(s) else { return };
        self.utc = String::from_utf8_lossy(&t.text[..t.text_len as usize]).into_owned();
        self.tdt_unix = t.unix;
        self.tdt_at = self.stream_clock;
    }

    fn parse_tvct(&mut self, s: &[u8]) {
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

    fn psip_eit(&mut self, s: &[u8]) {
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

    fn psip_ett(&mut self, s: &[u8]) {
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

fn lang3(b: &[u8; 3]) -> String {
    b.iter()
        .filter(|c| c.is_ascii_graphic())
        .map(|&c| c as char)
        .collect()
}

fn span(s: &[u8], sp: onair_ts::Span) -> &[u8] {
    let a = (sp.off as usize).min(s.len());
    let b = (a + sp.len as usize).min(s.len());
    &s[a..b]
}

fn bound_events(evs: &mut BTreeMap<u16, EpgEvent>) {
    while evs.len() > MAX_EVENTS_PER_SERVICE {
        let Some(oldest) = evs.iter().min_by_key(|(_, e)| e.start).map(|(k, _)| *k) else {
            break;
        };
        evs.remove(&oldest);
    }
}

impl TsSink for TsDemux {
    fn push_packet(&mut self, p: &[u8; TS_PACKET]) {
        let Some(hd) = onair_ts::packet::packet_header(p) else {
            return;
        };
        let pid = hd.pid as u16;
        self.total += 1;
        self.total_win += 1;
        let psi = self.is_psi_pid(pid);
        let st = self.pids.entry(pid).or_insert_with(|| PidState {
            last_cc: -1,
            resync: true,
            ..Default::default()
        });
        st.packets += 1;
        st.bytes_win += 188;
        if pid == NULL_PID {
            self.nulls += 1;
            return;
        }
        if hd.tei != 0 {
            self.tei += 1;
            st.tei += 1;
            return;
        }
        let afc = hd.afc;
        if afc & 1 != 0 {
            if hd.scr != 0 {
                st.scr_win += 1;
            } else {
                st.clr_win += 1;
            }
            if st.scr_win + st.clr_win >= 512 {
                st.scr_win /= 2;
                st.clr_win /= 2;
            }
            st.scrambled = st.scr_win > st.clr_win;
            let cc = hd.cc;
            if !st.resync && st.last_cc >= 0 && cc != (st.last_cc + 1) & 15 && cc != st.last_cc {
                st.cc_errors += 1;
                self.cc_err += 1;
            }
            st.last_cc = cc;
            st.resync = false;
        } else if afc == 2 {
            st.resync = false;
        }
        if afc & 1 == 0 || hd.scr != 0 || hd.payload_off < 0 || !psi {
            return;
        }
        let d = &p[hd.payload_off as usize..];
        let sb = self.sec.entry(pid).or_default();
        if hd.pusi != 0 {
            let ptr = d[0] as usize;
            if 1 + ptr > d.len() {
                sb.data.clear();
                sb.active = false;
                return;
            }
            if sb.active && ptr > 0 {
                sb.data.extend_from_slice(&d[1..1 + ptr]);
                self.drain_sections(pid);
            }
            let sb = self.sec.entry(pid).or_default();
            sb.data.clear();
            sb.data.extend_from_slice(&d[1 + ptr..]);
            sb.active = true;
            self.drain_sections(pid);
        } else if sb.active {
            sb.data.extend_from_slice(d);
            if sb.data.len() > 4096 + 3 + 188 {
                sb.data.clear();
                sb.active = false;
                return;
            }
            self.drain_sections(pid);
        }
    }

    fn mark_loss(&mut self) {
        for p in self.pids.values_mut() {
            p.resync = true;
        }
        for s in self.sec.values_mut() {
            s.active = false;
            s.data.clear();
        }
    }
}
