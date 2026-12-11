// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Atsc3Receiver {
    pub(super) fn on_udp(&mut self, d: UdpDatagram, _plp: u32) {
        if d.dst_ip == LLS_ADDRESS && d.dst_port == LLS_PORT {
            for t in parse_lls_all(&d.payload) {
                self.stats.lls_tables += 1;
                if let Some(l) = &mut self.log
                    && l.lls.len() < 10_000
                {
                    l.lls.push((t.table_id, t.xml.clone()));
                }
                if t.table_id == 4 {
                    self.alerts = parse_aeat(&t.xml);
                    for a in self.alerts.clone() {
                        let d = Decode::new(
                            ATSC3,
                            format!("Emergency alert {}: {} {}", a.id, a.event_desc, a.text),
                        )
                        .field("id", &a.id)
                        .field("issuer", &a.issuer)
                        .field("type", &a.kind)
                        .field("priority", &a.priority)
                        .field("event", &a.event_code)
                        .field("location", &a.location)
                        .field("text", &a.text);
                        self.announce(format!("aeat {}", a.id), d, format!("{a:?}"));
                    }
                    continue;
                }
                let Some(slt) = t.slt else { continue };
                self.lls.insert(t.group_id, slt.services);
                if self.lls.len() > 32 {
                    self.lls.pop_first();
                }
                self.services = self.lls.values().flatten().cloned().collect();
                self.services.truncate(256);
                for s in self.services.clone() {
                    let d = Decode::new(
                        ATSC3,
                        format!(
                            "Service {} {}.{}: {} ({})",
                            s.service_id,
                            s.major,
                            s.minor,
                            s.short_name,
                            category(s.category)
                        ),
                    )
                    .field("service_id", s.service_id)
                    .field("channel", format!("{}.{}", s.major, s.minor))
                    .field("name", &s.short_name)
                    .field("category", category(s.category))
                    .field("protocol", protocol(s.sls_protocol))
                    .field(
                        "sls",
                        format!("{}:{}", ip_to_string(s.sls_dst_ip), s.sls_dst_port),
                    )
                    .field("hidden", s.hidden)
                    .field("protected", s.protected);
                    self.announce(format!("svc {}", s.service_id), d, format!("{s:?}"));
                }
                self.choose_service();
            }
            return;
        }
        let Some(r) = &mut self.route else { return };
        let had = r.have_stsid;
        let Some(objs) = r.push(&d) else { return };
        if r.have_stsid && !had {
            let comps: Vec<String> = r
                .components
                .iter()
                .map(|c| format!("{} tsi {} ({})", c.content_type, c.tsi, c.rep_id))
                .collect();
            let sid = self.selected.unwrap_or(0);
            let d = Decode::new(
                ATSC3,
                format!("Service {sid}: {} ROUTE components", comps.len()),
            )
            .field("service_id", sid)
            .field("components", comps.join(", "));
            self.announce(format!("stsid {sid}"), d, comps.join(","));
        }
        for (c, o) in objs {
            self.on_object(&c, o);
        }
    }

    pub(super) fn choose_service(&mut self) {
        let pick = if self.want != 0 {
            self.services.iter().find(|s| s.service_id == self.want)
        } else {
            let ok = |s: &&SltService| !s.hidden && s.sls_protocol == 1;
            self.services
                .iter()
                .filter(ok)
                .find(|s| s.category == 1)
                .or_else(|| self.services.iter().filter(ok).find(|s| s.category == 2))
        };
        let Some(s) = pick.cloned() else { return };
        if self.selected == Some(s.service_id) && self.route.is_some() {
            return;
        }
        self.selected = Some(s.service_id);
        self.route = None;
        self.remux = None;
        self.last_init.clear();
        self.comp_ids.clear();
        if s.sls_protocol != 1 {
            return;
        }
        self.route = Some(RouteService::new(s.sls_dst_ip, s.sls_dst_port));
        self.remux = Some(Remux::new(
            s.service_id.min(65535) as u16,
            &s.short_name,
            "ATSC 3.0",
        ));
        self.fe.reset();
    }

    pub(super) fn on_object(&mut self, c: &RouteComponent, o: RouteObject) {
        self.stats.route_objects += 1;
        let key = (c.dst_ip, c.dst_port, c.tsi);
        let n = self.comp_ids.len() as u32 + 1;
        let id = *self.comp_ids.entry(key).or_insert(n);
        let box_init = o.data.len() >= 8 && (&o.data[4..8] == b"ftyp" || &o.data[4..8] == b"moov");
        let init = (5..=7).contains(&o.code_point) || box_init;
        let deliver = if init {
            if self.last_init.get(&id) == Some(&o.data) {
                false
            } else {
                self.last_init.insert(id, o.data.clone());
                true
            }
        } else {
            self.last_init.contains_key(&id)
        };
        if deliver && let Some(rm) = &mut self.remux {
            rm.push(id, &o.data);
            let pk = rm.take();
            if !self.saw_ts {
                for p in &pk {
                    self.fe.push_packet(p);
                }
                self.stats.ts_packets += pk.len() as u64;
            }
        }
        if let Some(l) = &mut self.log
            && l.objects.len() < 10_000
        {
            l.objects.push(o);
        }
    }

    pub(super) fn tables(&self) -> Vec<TableOut> {
        let mut t = Vec::new();
        t.push(TableOut {
            key: "atsc3_services".into(),
            title: "ATSC 3.0 services (SLT)".into(),
            columns: [
                "Service", "Channel", "Name", "Category", "Protocol", "SLS", "Playing",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .services
                .iter()
                .map(|s| {
                    vec![
                        s.service_id.to_string(),
                        format!("{}.{}", s.major, s.minor),
                        s.short_name.clone(),
                        category(s.category).into(),
                        protocol(s.sls_protocol).into(),
                        format!("{}:{}", ip_to_string(s.sls_dst_ip), s.sls_dst_port),
                        if self.selected == Some(s.service_id) {
                            "yes"
                        } else {
                            ""
                        }
                        .into(),
                    ]
                })
                .collect(),
        });
        if let Some(r) = &self.route {
            t.push(TableOut {
                key: "atsc3_components".into(),
                title: "ROUTE components of the service played".into(),
                columns: [
                    "TSI",
                    "Type",
                    "Representation",
                    "Language",
                    "Session",
                    "PLP",
                ]
                .iter()
                .map(|s| s.to_string())
                .collect(),
                rows: r
                    .components
                    .iter()
                    .map(|c| {
                        vec![
                            c.tsi.to_string(),
                            c.content_type.clone(),
                            c.rep_id.clone(),
                            c.lang.clone(),
                            format!("{}:{}", ip_to_string(c.dst_ip), c.dst_port),
                            c.plp.map(|p| p.to_string()).unwrap_or_default(),
                        ]
                    })
                    .collect(),
            });
        }
        if self.info.fft > 0 {
            const MODS: [&str; 6] = ["QPSK", "16QAM", "64QAM", "256QAM", "1024QAM", "4096QAM"];
            let i = &self.info;
            let mut rows = vec![vec![
                "frame".into(),
                format!(
                    "{}K FFT, guard {} samples, pilots SP{}",
                    i.fft / 1024,
                    i.guard,
                    i.sp_pattern
                ),
                format!(
                    "{} symbols + {} preamble, BSID {}",
                    i.symbols, i.preamble_symbols, i.bsid
                ),
            ]];
            for p in &i.plps {
                rows.push(vec![
                    format!("PLP {}", p.id),
                    format!(
                        "{} {}/15 {}K, TI {}",
                        MODS.get(p.modulation as usize).unwrap_or(&"?"),
                        p.cod + 2,
                        if p.fec_type & 1 == 1 { 64 } else { 16 },
                        p.ti
                    ),
                    format!("{} of {} FEC blocks decoded", p.blocks_ok, p.blocks),
                ]);
            }
            t.push(TableOut {
                key: "atsc3_frame".into(),
                title: "ATSC 3.0 physical layer".into(),
                columns: vec!["Item".into(), "Setting".into(), "State".into()],
                rows,
            });
        }
        t
    }
}
