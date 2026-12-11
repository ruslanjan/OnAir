// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The transport stream analyser: PSI/SI section reassembly and the tables (PAT, PMT, SDT, NIT, EIT present /
//! following and schedule, TDT / TOT, ATSC TVCT / CVCT, MGT, EIT, ETT, STT), per-PID statistics and the service list.
//! The section parsers are `rusty_air_sdr_ts`; this keeps the state (port of `core/src/tv/ts.cpp`, `TsDemux`).
use crate::psip::{self, PsipState};
use crate::text::{Encoding, dvb_text};
use crate::ts::{NULL_PID, TS_PACKET, TsSink};
use rusty_air_sdr_ts::crc::mpeg_crc32;
use rusty_air_sdr_ts::{eit, si};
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

fn lang3(b: &[u8; 3]) -> String {
    b.iter()
        .filter(|c| c.is_ascii_graphic())
        .map(|&c| c as char)
        .collect()
}

fn span(s: &[u8], sp: rusty_air_sdr_ts::Span) -> &[u8] {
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
        let Some(hd) = rusty_air_sdr_ts::packet::packet_header(p) else {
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

mod parse_pmt;
mod snapshot;
