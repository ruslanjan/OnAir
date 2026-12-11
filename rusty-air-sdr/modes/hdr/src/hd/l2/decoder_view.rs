// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The decoding logic is adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the
// transfer frame and PDU parsing from src/frame.c, the SIS messages from src/pids.c, the ID3, SIG and LOT handling from src/output.c.
// Port of `core/src/hdr/hdr_l2.cpp`, `hdr_l2_aas.cpp` and the decoder half of `hdr_l2_enc.cpp`.

use super::*;

impl L2Decoder {
    pub fn view(&self) -> L2View {
        let s = &*self.sis;
        let mut t = L2View {
            call_sign: s.short_name.clone(),
            country: s.country.clone(),
            facility_id: s.facility,
            ..Default::default()
        };
        if s.uname_done {
            let n = cstr_len(&s.uname, 12);
            t.station_name = text_enc(s.uname_enc, &s.uname[..n]);
            if s.uname_append != 0 {
                t.station_name.push_str("-FM");
            }
        }
        if s.long_done {
            t.long_name = latin1(&s.long_name[..cstr_len(&s.long_name, 56)]);
        }
        if s.slogan_done {
            t.slogan = text_enc(
                s.slogan_enc,
                &s.slogan[..(s.slogan_len.max(0) as usize).min(127)],
            );
        }
        if s.msg_done {
            t.message = text_enc(s.msg_enc, &s.msg[..(s.msg_len as usize).min(264)]);
        }
        if s.alert_done && s.alert_len > s.alert_cnt {
            t.alert = text_enc(
                s.alert_enc,
                &s.alert[s.alert_cnt as usize..s.alert_len as usize],
            );
        }
        if !s.lat.is_nan() && !s.lon.is_nan() {
            t.location = Some((s.lat, s.lon, s.alt));
        }
        // programs: from the PDUs, the SIG and the SIS service descriptors
        let mut pm: BTreeMap<i32, HdrProgram> =
            self.progs.iter().map(|(k, v)| (*k, v.p.clone())).collect();
        for (i, a) in s.asd.iter().enumerate().take(8) {
            if a.ptype < 0 {
                continue;
            }
            let p = pm
                .entry(i as i32)
                .or_insert_with(|| HdrProgram::new(i as i32));
            p.in_sis = true;
            if p.ptype < 0 {
                p.ptype = a.ptype;
            }
            p.sound_exp = a.sound;
            p.access = a.access;
        }
        t.programs = pm
            .into_values()
            .filter(|p| p.on_air || p.in_sis || p.in_sig)
            .collect();
        for sv in &self.sig_services {
            let program = if sv.audio {
                sv.comps
                    .iter()
                    .filter(|c| c.audio)
                    .map(|c| c.port)
                    .next_back()
                    .unwrap_or(-1)
            } else {
                -1
            };
            for c in sv.comps.iter().filter(|c| !c.audio) {
                let (packets, bytes) = self.port_count.get(&c.port).copied().unwrap_or((0, 0));
                t.data_services.push(HdrDataService {
                    from_sig: true,
                    service: sv.number,
                    name: sv.name.clone(),
                    program,
                    port: c.port,
                    aas_type: c.ctype,
                    mime: c.mime,
                    sd_type: c.sd_type,
                    sis_mime: -1,
                    packets,
                    bytes,
                });
            }
        }
        for d in &s.dsd {
            t.data_services.push(HdrDataService {
                from_sig: false,
                service: -1,
                program: -1,
                port: -1,
                aas_type: -1,
                sd_type: d.dtype,
                sis_mime: d.mime,
                ..Default::default()
            });
        }
        t.lots = self.lots.values().map(|l| l.info.clone()).collect();
        t.lots.sort_by(|a, b| b.time_sec.total_cmp(&a.time_sec));
        t.lot_version = self.lot_version;
        t.pids_ok = self.pids_ok;
        t.pids_bad = self.pids_bad;
        t.pdus = self.pdus;
        t.aas_ok = self.aas_ok;
        t.aas_bad = self.aas_bad;
        t.psd_seen = self.now - self.last_psd < 10.0;
        t.data_seen = self.now - self.last_data < 10.0;
        t.data_valid = !s.short_name.is_empty() || !self.progs.is_empty();
        t
    }
}
