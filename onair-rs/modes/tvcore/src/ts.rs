// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Transport stream plumbing (ISO/IEC 13818-1): the [`TsSink`] a demodulator pushes packets into, PES reassembly and
//! header parsing, the PCR, byte-stream alignment, RTP payloads and the single-service filter.

use onair_ts::crc::mpeg_crc32;

/// Size of a transport stream packet.
pub const TS_PACKET: usize = 188;
/// The null packet PID.
pub const NULL_PID: u16 = 0x1FFF;

/// Where a demodulator (DVB-T/T2, ATSC, ISDB-T, DVB-S/S2, DTMB, DVB-C, CMMB, IPTV) delivers its transport stream.
///
/// Packets must start with the sync byte 0x47; others are ignored by the implementations of this crate. Call
/// [`TsSink::mark_loss`] when data was lost before the next packet (an uncorrectable FEC block, a dropped frame):
/// continuity errors are then not counted and partial sections and PES packets are dropped.
pub trait TsSink {
    /// One 188 byte packet.
    fn push_packet(&mut self, pkt: &[u8; TS_PACKET]);
    /// Packets back to back (a multiple of 188 bytes; a tail is ignored).
    fn push_packets(&mut self, data: &[u8]) {
        for c in data.chunks_exact(TS_PACKET) {
            if let Ok(p) = <&[u8; TS_PACKET]>::try_from(c) {
                self.push_packet(p);
            }
        }
    }
    /// Data was lost before the next packet.
    fn mark_loss(&mut self) {}
}

/// A sink that keeps packets in a vector (tests, a demodulator that hands its packets on later).
impl TsSink for Vec<[u8; TS_PACKET]> {
    fn push_packet(&mut self, pkt: &[u8; TS_PACKET]) {
        self.push(*pkt);
    }
}

/// The PID of a packet.
pub fn pid_of(p: &[u8]) -> u16 {
    if p.len() < 3 {
        return NULL_PID;
    }
    (((p[1] & 0x1F) as u16) << 8) | p[2] as u16
}

/// First payload byte of a packet, `None` when it has none (or the adaptation field fills it).
pub fn payload_offset(p: &[u8]) -> Option<usize> {
    let h = onair_ts::packet::packet_header(p)?;
    if h.payload_off < 0 || h.payload_off as usize >= p.len().min(TS_PACKET) {
        return None;
    }
    Some(h.payload_off as usize)
}

/// The PCR of a packet in seconds (27 MHz clock), `None` when it carries none.
pub fn pcr_seconds(p: &[u8]) -> Option<f64> {
    if p.len() < 12 || p[0] != 0x47 || p[3] & 0x20 == 0 || p[4] < 7 || p[5] & 0x10 == 0 {
        return None;
    }
    let b = &p[6..12];
    let base = ((b[0] as u64) << 25)
        | ((b[1] as u64) << 17)
        | ((b[2] as u64) << 9)
        | ((b[3] as u64) << 1)
        | ((b[4] >> 7) as u64);
    let ext = (((b[4] & 1) as u64) << 8) | b[5] as u64;
    Some((base * 300 + ext) as f64 / 27e6)
}

/// The header of a PES packet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PesHeader {
    pub stream_id: u8,
    /// PTS in seconds (90 kHz ticks / 90000), if present.
    pub pts: Option<f64>,
    /// DTS in seconds, if present.
    pub dts: Option<f64>,
    /// First byte of the elementary stream data.
    pub payload: usize,
}

fn ts33(q: &[u8]) -> f64 {
    let t = (((q[0] >> 1) & 7) as u64) << 30
        | (q[1] as u64) << 22
        | ((q[2] >> 1) as u64) << 15
        | (q[3] as u64) << 7
        | (q[4] >> 1) as u64;
    t as f64 / 90000.0
}

/// Parse a PES header (`None`: no start code, or the header runs past the data).
pub fn parse_pes_header(p: &[u8]) -> Option<PesHeader> {
    if p.len() < 6 || p[0] != 0 || p[1] != 0 || p[2] != 1 {
        return None;
    }
    let sid = p[3];
    // streams without the optional header (program stream map, padding, private 2, ECM/EMM, directory)
    if matches!(sid, 0xBC | 0xBE | 0xBF | 0xF0 | 0xF1 | 0xF2 | 0xF8 | 0xFF) {
        return Some(PesHeader {
            stream_id: sid,
            payload: 6,
            ..Default::default()
        });
    }
    if p.len() < 9 || p[6] & 0xC0 != 0x80 {
        return None;
    }
    let hl = p[8] as usize;
    if 9 + hl > p.len() {
        return None;
    }
    let flags = p[7] >> 6;
    let mut h = PesHeader {
        stream_id: sid,
        payload: 9 + hl,
        ..Default::default()
    };
    if flags & 2 != 0 && hl >= 5 {
        h.pts = Some(ts33(&p[9..14]));
        if flags == 3 && hl >= 10 {
            h.dts = Some(ts33(&p[14..19]));
        }
    }
    Some(h)
}

/// Reassembles the PES packets of one PID. A PES ends at the next payload unit start, or when its stated length is
/// complete; a continuity gap drops the partial packet. Bounded: a PES longer than `max` bytes is dropped.
#[derive(Clone, Debug)]
pub struct PesAssembler {
    pid: u16,
    buf: Vec<u8>,
    active: bool,
    need: usize,
    cc: i32,
    max: usize,
    /// PES packets dropped (gap, too long).
    pub dropped: u64,
}

impl PesAssembler {
    /// Follow `pid`; `max` bounds one PES packet (a video access unit can be a few MB).
    pub fn new(pid: u16, max: usize) -> Self {
        PesAssembler {
            pid,
            buf: Vec::new(),
            active: false,
            need: 0,
            cc: -1,
            max: max.max(188),
            dropped: 0,
        }
    }

    pub fn pid(&self) -> u16 {
        self.pid
    }

    /// Forget the partial packet.
    pub fn reset(&mut self) {
        self.buf.clear();
        self.active = false;
        self.need = 0;
        self.cc = -1;
    }

    /// Data was lost: the partial packet is dropped.
    pub fn loss(&mut self) {
        if self.active {
            self.dropped += 1;
        }
        self.reset();
    }

    /// Feed one packet (others PIDs are ignored); `done` is called with every complete PES packet.
    pub fn push(&mut self, p: &[u8], mut done: impl FnMut(&[u8])) {
        if p.len() < TS_PACKET || p[0] != 0x47 || pid_of(p) != self.pid || p[1] & 0x80 != 0 {
            return;
        }
        let Some(off) = payload_offset(p) else { return };
        let pusi = p[1] & 0x40 != 0;
        let cc = (p[3] & 15) as i32;
        if self.cc >= 0 && !pusi {
            if cc == self.cc {
                return; // a duplicate packet
            }
            if cc != (self.cc + 1) & 15 && self.active {
                self.dropped += 1;
                self.buf.clear();
                self.active = false;
            }
        }
        self.cc = cc;
        if pusi {
            if self.active && !self.buf.is_empty() {
                done(&self.buf);
            }
            self.buf.clear();
            self.active = true;
            self.need = 0;
        }
        if !self.active {
            return;
        }
        if self.buf.len() + (TS_PACKET - off) > self.max {
            self.dropped += 1;
            self.buf.clear();
            self.active = false;
            return;
        }
        self.buf.extend_from_slice(&p[off..TS_PACKET]);
        if self.need == 0
            && self.buf.len() >= 6
            && self.buf[0] == 0
            && self.buf[1] == 0
            && self.buf[2] == 1
        {
            let l = ((self.buf[4] as usize) << 8) | self.buf[5] as usize;
            if l > 0 {
                self.need = l + 6;
            }
        }
        if self.need > 0 && self.buf.len() >= self.need {
            self.buf.truncate(self.need);
            done(&self.buf);
            self.buf.clear();
            self.active = false;
            self.need = 0;
        }
    }

    /// Hand out the packet being built (at the end of a stream, for a PES of unbounded length).
    pub fn flush(&mut self, mut done: impl FnMut(&[u8])) {
        if self.active && !self.buf.is_empty() {
            done(&self.buf);
        }
        self.buf.clear();
        self.active = false;
    }
}

/// Keeps 188 byte alignment of a byte stream: finds the sync byte (confirmed by the next one), drops junk, holds the tail.
#[derive(Default, Debug, Clone)]
pub struct TsAligner {
    buf: Vec<u8>,
    /// Times the sync was lost.
    pub resyncs: u64,
}

impl TsAligner {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.buf.clear();
    }

    /// Append bytes; whole packets go to `out` (a multiple of 188 bytes, possibly empty).
    pub fn feed(&mut self, d: &[u8], out: &mut Vec<u8>) {
        out.clear();
        self.buf.extend_from_slice(d);
        let sz = self.buf.len();
        let mut pos = 0;
        while pos + TS_PACKET <= sz {
            let b = &self.buf;
            if b[pos] == 0x47 && (pos + TS_PACKET == sz || b[pos + TS_PACKET] == 0x47) {
                out.extend_from_slice(&b[pos..pos + TS_PACKET]);
                pos += TS_PACKET;
                continue;
            }
            let mut k = pos + 1;
            let mut found = false;
            while k + TS_PACKET < sz {
                if b[k] == 0x47 && b[k + TS_PACKET] == 0x47 {
                    found = true;
                    break;
                }
                k += 1;
            }
            self.resyncs += 1;
            if !found {
                pos = if sz > TS_PACKET { sz - TS_PACKET } else { pos };
                break;
            }
            pos = k;
        }
        self.buf.drain(..pos);
        // bounded: never more than two packets are held
        if self.buf.len() > 2 * TS_PACKET {
            let cut = self.buf.len() - 2 * TS_PACKET;
            self.buf.drain(..cut);
        }
    }
}

/// The payload of an RTP packet (RFC 3550) and its sequence number; `None` when it is not RTP or does not carry a
/// transport stream (payload type 33, or a dynamic type whose payload starts with 0x47).
pub fn rtp_payload(d: &[u8]) -> Option<(&[u8], u16)> {
    let n = d.len();
    if n < 12 || d[0] >> 6 != 2 || d[0] == 0x47 {
        return None;
    }
    let cc = (d[0] & 15) as usize;
    let mut off = 12 + 4 * cc;
    if d[0] & 0x10 != 0 {
        if off + 4 > n {
            return None;
        }
        off += 4 + 4 * (((d[off + 2] as usize) << 8) | d[off + 3] as usize);
    }
    let mut end = n;
    if d[0] & 0x20 != 0 {
        let pad = d[n - 1] as usize;
        if pad > n.saturating_sub(off) {
            return None;
        }
        end = n - pad;
    }
    if off >= end {
        return None;
    }
    let pt = d[1] & 0x7F;
    if pt != 33 && d[off] != 0x47 {
        return None;
    }
    Some((&d[off..end], ((d[2] as u16) << 8) | d[3] as u16))
}

/// Selects one service from a multiplex: passes its PMT, PCR and elementary stream PIDs (and the SI PIDs unless strict)
/// and replaces the PAT with a single-program one.
#[derive(Clone, Debug, Default)]
pub struct ServiceFilter {
    sid: Option<u16>,
    strict: bool,
    pass: Vec<u16>,
    pat_cc: u8,
    pat_pmt: u16,
    pat_tsid: u16,
}

impl ServiceFilter {
    /// `None` passes the whole multiplex. `strict`: only the service's own PIDs (no SDT, EIT, TDT).
    pub fn new(sid: Option<u16>, strict: bool) -> Self {
        ServiceFilter {
            sid,
            strict,
            ..Default::default()
        }
    }

    pub fn selected(&self) -> Option<u16> {
        self.sid
    }

    /// Learn the PIDs of the service from the demultiplexer's view (call when it changes).
    pub fn update(&mut self, snap: &crate::demux::TsSnapshot) {
        let Some(sid) = self.sid else { return };
        if let Some(sv) = snap.services.iter().find(|s| s.id == sid && s.have_pmt) {
            self.pass.clear();
            self.pass.push(sv.pmt_pid);
            self.pass.push(sv.pcr_pid);
            if !self.strict {
                self.pass.extend_from_slice(&[0x11, 0x12, 0x14]);
            }
            self.pass.extend(sv.streams.iter().map(|s| s.pid));
            self.pat_pmt = sv.pmt_pid;
            self.pat_tsid = snap.tsid;
        }
    }

    /// The packet to forward (possibly rewritten), or `None` to drop it.
    pub fn process(&mut self, p: &[u8; TS_PACKET]) -> Option<[u8; TS_PACKET]> {
        let Some(sid) = self.sid else { return Some(*p) };
        if self.pass.is_empty() {
            return None;
        }
        let pid = pid_of(p);
        if pid == 0 {
            if p[1] & 0x40 == 0 {
                return None;
            }
            let mut out = [0u8; TS_PACKET];
            onair_ts::packet::pat_packet(
                self.pat_tsid as i32,
                sid as i32,
                self.pat_pmt as i32,
                self.pat_cc as i32,
                &mut out,
            );
            self.pat_cc = (self.pat_cc + 1) & 15;
            return Some(out);
        }
        self.pass.contains(&pid).then_some(*p)
    }
}

/// Build a packet: header with the PID, PUSI, continuity counter, payload, stuffed with an adaptation field when the
/// payload is shorter than 184 bytes. Returns the number of payload bytes used.
pub fn build_packet(
    pid: u16,
    pusi: bool,
    cc: u8,
    pcr: Option<u64>,
    payload: &[u8],
    out: &mut [u8; TS_PACKET],
) -> usize {
    out[0] = 0x47;
    out[1] = ((pid >> 8) as u8 & 0x1F) | if pusi { 0x40 } else { 0 };
    out[2] = pid as u8;
    let mut af: Vec<u8> = Vec::new();
    if let Some(base) = pcr {
        af.push(0x10);
        let b = base & ((1 << 33) - 1);
        af.extend_from_slice(&[
            (b >> 25) as u8,
            (b >> 17) as u8,
            (b >> 9) as u8,
            (b >> 1) as u8,
            ((b & 1) << 7) as u8 | 0x7E,
            0,
        ]);
    }
    let room_no_af = 184;
    let af_len_min = if af.is_empty() { 0 } else { 1 + af.len() };
    let n = payload.len().min(room_no_af - af_len_min);
    let stuffing_total = 184 - n; // bytes of adaptation field incl. its length byte
    if stuffing_total == 0 {
        out[3] = 0x10 | (cc & 15);
        out[4..4 + n].copy_from_slice(&payload[..n]);
        return n;
    }
    out[3] = 0x30 | (cc & 15);
    out[4] = (stuffing_total - 1) as u8;
    let mut i = 5;
    if stuffing_total > 1 {
        if af.is_empty() {
            out[5] = 0;
            i = 6;
        } else {
            out[5..5 + af.len()].copy_from_slice(&af);
            i = 5 + af.len();
        }
    }
    while i < 4 + stuffing_total {
        out[i] = 0xFF;
        i += 1;
    }
    out[4 + stuffing_total..].copy_from_slice(&payload[..n]);
    n
}

/// Split a PSI section into packets (pointer field 0 in the first), with continuity counters from `cc`; the last
/// packet is padded with 0xFF.
pub fn section_packets(pid: u16, section: &[u8], cc: &mut u8, out: &mut Vec<[u8; TS_PACKET]>) {
    let mut data = Vec::with_capacity(section.len() + 1);
    data.push(0);
    data.extend_from_slice(section);
    let mut first = true;
    let mut i = 0;
    while i < data.len() {
        let mut p = [0xFFu8; TS_PACKET];
        p[0] = 0x47;
        p[1] = ((pid >> 8) as u8 & 0x1F) | if first { 0x40 } else { 0 };
        p[2] = pid as u8;
        p[3] = 0x10 | (*cc & 15);
        *cc = (*cc + 1) & 15;
        let n = (data.len() - i).min(184);
        p[4..4 + n].copy_from_slice(&data[i..i + n]);
        i += n;
        first = false;
        out.push(p);
    }
}

/// Complete a section: set the section_length and append the CRC-32. `body` starts with the table_id and has room
/// for the 3 header bytes (the length bytes are overwritten).
pub fn finish_section(mut s: Vec<u8>) -> Vec<u8> {
    let len = s.len() + 4 - 3;
    s[1] = (s[1] & 0xF0) | ((len >> 8) as u8 & 0x0F);
    s[2] = len as u8;
    let crc = mpeg_crc32(&s);
    s.extend_from_slice(&crc.to_be_bytes());
    s
}

/// Packetise a PES packet on `pid`; the first packet may carry a PCR (90 kHz base).
pub fn pes_packets(
    pid: u16,
    pes: &[u8],
    cc: &mut u8,
    pcr: Option<u64>,
    out: &mut Vec<[u8; TS_PACKET]>,
) {
    let mut i = 0;
    let mut first = true;
    while i < pes.len() || first {
        let mut p = [0u8; TS_PACKET];
        let n = build_packet(
            pid,
            first,
            *cc,
            if first { pcr } else { None },
            &pes[i..],
            &mut p,
        );
        *cc = (*cc + 1) & 15;
        i += n;
        first = false;
        out.push(p);
        if n == 0 && i >= pes.len() {
            break;
        }
    }
}

/// A PES packet: header with an optional PTS (seconds) and the data. `len0`: write PES_packet_length 0 (video).
pub fn make_pes(stream_id: u8, pts: Option<f64>, data: &[u8], len0: bool) -> Vec<u8> {
    let mut v = vec![0, 0, 1, stream_id, 0, 0, 0x80, 0, 0];
    if let Some(t) = pts {
        let t = (t.max(0.0) * 90000.0).round() as u64 & ((1 << 33) - 1);
        v[7] = 0x80;
        v[8] = 5;
        v.extend_from_slice(&[
            0x21 | ((t >> 29) as u8 & 0x0E),
            (t >> 22) as u8,
            0x01 | ((t >> 14) as u8 & 0xFE),
            (t >> 7) as u8,
            0x01 | ((t << 1) as u8 & 0xFE),
        ]);
    }
    v.extend_from_slice(data);
    let l = v.len() - 6;
    if !len0 && l <= 0xFFFF {
        v[4] = (l >> 8) as u8;
        v[5] = l as u8;
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pes_roundtrip_and_pcr() {
        let data: Vec<u8> = (0..1000u32).map(|i| i as u8).collect();
        let pes = make_pes(0xC0, Some(12.5), &data, false);
        let h = parse_pes_header(&pes).unwrap();
        assert_eq!(h.stream_id, 0xC0);
        assert!((h.pts.unwrap() - 12.5).abs() < 1e-4);
        assert_eq!(&pes[h.payload..], &data[..]);
        let mut pk = Vec::new();
        let mut cc = 0;
        pes_packets(0x101, &pes, &mut cc, Some(90000 * 3), &mut pk);
        assert!((pcr_seconds(&pk[0]).unwrap() - 3.0).abs() < 1e-6);
        let mut a = PesAssembler::new(0x101, 1 << 20);
        let mut got = Vec::new();
        for p in &pk {
            a.push(p, |x| got.push(x.to_vec()));
        }
        assert_eq!(got, vec![pes]);
    }

    #[test]
    fn aligner_resyncs() {
        let mut pk = Vec::new();
        let mut cc = 0;
        section_packets(0x10, &[0x40, 0xF0, 0x00, 1, 2, 3], &mut cc, &mut pk);
        section_packets(0x10, &[0x40, 0xF0, 0x00, 1, 2, 3], &mut cc, &mut pk);
        section_packets(0x10, &[0x40, 0xF0, 0x00, 1, 2, 3], &mut cc, &mut pk);
        let mut bytes = vec![1u8, 2, 3, 0x47, 9];
        for p in &pk {
            bytes.extend_from_slice(p);
        }
        let mut al = TsAligner::new();
        let mut all = Vec::new();
        let mut out = Vec::new();
        for c in bytes.chunks(37) {
            al.feed(c, &mut out);
            all.extend_from_slice(&out);
        }
        assert_eq!(all.len(), 3 * 188);
        assert!(al.resyncs >= 1);
    }

    #[test]
    fn rtp() {
        let mut d = vec![0x80, 33, 0, 5, 0, 0, 0, 0, 0, 0, 0, 1];
        d.extend_from_slice(&[0x47; 188]);
        let (p, seq) = rtp_payload(&d).unwrap();
        assert_eq!((p.len(), seq), (188, 5));
        assert!(rtp_payload(&[0x47; 188]).is_none());
        assert!(rtp_payload(&[0xA0; 12]).is_none());
    }
}
