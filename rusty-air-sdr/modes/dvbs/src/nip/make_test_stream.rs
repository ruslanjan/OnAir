// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl NipStack {
    pub fn new() -> Self {
        Self::default()
    }

    /// What happened since the last call.
    pub fn take_events(&mut self) -> Vec<NipEvent> {
        std::mem::take(&mut self.events)
    }

    pub(super) fn push_event(&mut self, e: NipEvent) {
        if self.events.len() < 1024 {
            self.events.push(e);
        }
    }

    pub(super) fn clear_docs(&mut self) {
        self.sessions.clear();
        self.kinds.clear();
        self.lists.clear();
        self.nif = None;
        self.sif = None;
        self.gateway = GatewayConfig::default();
    }

    /// One whole IP packet.
    pub fn ip(&mut self, pkt: &[u8]) {
        let Some(info) = crate::ip::parse_ip(pkt) else {
            return;
        };
        if info.v6 {
            return;
        }
        let Some((_, dport, payload)) = crate::ip::udp_payload(pkt, &info) else {
            return;
        };
        self.udp += 1;
        let group = crate::ip::addr_string(&info.dst, false);
        let src = crate::ip::addr_string(&info.src, false);
        let name = if dport == ANNOUNCE_PORT && info.dst[..4] == ANNOUNCE_GROUP {
            if self.announce_source != src {
                let changed = !self.announce_source.is_empty();
                if changed {
                    self.stream_changes += 1;
                    self.clear_docs();
                }
                self.announce_source = src.clone();
                self.push_event(NipEvent::Announcement {
                    source: src.clone(),
                    changed,
                });
            }
            if !self.sessions.contains_key("announcement") {
                self.sessions.insert(
                    "announcement".into(),
                    Session {
                        name: "announcement".into(),
                        group: group.clone(),
                        source: src,
                        port: dport,
                        announcement: true,
                        flute: FluteReceiver::new(Some(0)),
                    },
                );
            }
            "announcement".to_string()
        } else {
            let Some(g) = self.gateway.sessions.iter().find(|g| {
                g.group == group && g.port == dport && g.protocol.eq_ignore_ascii_case("flute")
            }) else {
                return;
            };
            let name = format!("{group}:{dport}");
            if !self.sessions.contains_key(&name) {
                if self.sessions.len() >= MAX_SESSIONS {
                    return;
                }
                let tsi = g.tsi;
                self.sessions.insert(
                    name.clone(),
                    Session {
                        name: name.clone(),
                        group,
                        source: src,
                        port: dport,
                        announcement: false,
                        flute: FluteReceiver::new(tsi),
                    },
                );
            }
            name
        };
        let files = match self.sessions.get_mut(&name) {
            Some(s) => {
                s.flute.push(payload);
                s.flute.take_files()
            }
            None => return,
        };
        for f in files {
            self.file_done(&name, f.info, f.data);
        }
    }

    pub(super) fn file_done(&mut self, session: &str, info: FluteFileInfo, data: Vec<u8>) {
        let mut kind = kind_of_type(&info.ty);
        let xml_type = info.ty.to_ascii_lowercase().contains("xml");
        let text = std::str::from_utf8(&data).ok();
        if (kind.is_empty() || xml_type)
            && kind != "mpd"
            && data.len() < (4 << 20)
            && let Some(k) = text.map(document_kind).filter(|k| !k.is_empty())
        {
            kind = k;
        }
        if self.kinds.len() < 4096 {
            self.kinds.insert((session.to_string(), info.toi), kind);
        }
        let text = text.unwrap_or("");
        match kind {
            "nif" => {
                if let Some(x) = parse_nif(text) {
                    if self.nif.as_ref() != Some(&x) {
                        self.push_event(NipEvent::Nif(x.clone()));
                    }
                    self.nif = Some(x);
                }
            }
            "sif" => self.sif = parse_sif(text).or(self.sif.take()),
            "servicelist" => {
                if let Some(x) = parse_service_list(text) {
                    let key = if info.location.is_empty() {
                        x.name.clone()
                    } else {
                        info.location.clone()
                    };
                    if self.lists.get(&key) != Some(&x) {
                        self.push_event(NipEvent::ServiceList(x.clone()));
                    }
                    if self.lists.len() < 64 || self.lists.contains_key(&key) {
                        self.lists.insert(key, x);
                    }
                }
            }
            "gateway" => {
                if let Some(x) = parse_gateway_config(text) {
                    for g in x.sessions {
                        let ss = &mut self.gateway.sessions;
                        match ss
                            .iter()
                            .position(|o| o.group == g.group && o.port == g.port)
                        {
                            Some(i) => ss[i] = g,
                            None if ss.len() < MAX_SESSIONS => ss.push(g),
                            None => {}
                        }
                    }
                }
            }
            _ => {}
        }
        self.push_event(NipEvent::File {
            session: session.to_string(),
            info,
            kind,
            data,
        });
    }

    /// The latest complete file of that Content-Location, any session.
    pub fn file_data(&self, location: &str) -> Option<&[u8]> {
        self.sessions
            .values()
            .find_map(|s| s.flute.file_data(location))
    }

    /// Services in all the service lists.
    pub fn service_count(&self) -> usize {
        self.lists.values().map(|l| l.services.len()).sum()
    }
}

pub fn make_test_stream() -> NipTestStream {
    let stream = |link: &str, prov: &str, carrier: i64, svc: i64| NifStream {
        link_layer: link.into(),
        provider_name: prov.into(),
        carrier_id: carrier,
        link_id: 0,
        service_id: svc,
        isi: 0,
        ..Default::default()
    };
    let mut a = stream("GSE-Lite", "Test A", 1021, 0);
    a.s2x = true;
    a.receiver_profiles = "Broadcast services".into();
    a.s2x_mode = "S2X".into();
    a.frequency_khz = 1152300.0;
    a.polarization = "horizontal".into();
    a.roll_off = 0.25;
    a.symbol_rate_ks = 22000.0;
    let mut b = stream("TS", "Test B", 1028, 100);
    b.bootstrap = true;
    b.bootstrap_type = "Physical Network".into();
    b.bootstrap_status = "Active".into();
    b.frequency_khz = 1162700.0;
    b.polarization = "vertical".into();
    b.modulation = "8PSK".into();
    b.roll_off = 0.25;
    b.symbol_rate_ks = 30000.0;
    b.fec = "5/6".into();
    let mut c = stream("GSE-Lite", "", 500, 0);
    c.frequency_khz = 1000000.0;
    c.polarization = "horizontal".into();
    c.modulation = "QPSK".into();
    c.fec = "3/4".into();
    c.symbol_rate_ks = 27500.0;
    c.isi = -1;
    let nif = Nif {
        version: "2024-09-01T10:00:00Z".into(),
        ty: "Physical Network".into(),
        networks: vec![
            NifNetwork {
                actual: true,
                ty: "Satellite".into(),
                name: "TestSat".into(),
                provider_name: "RustyAirSDR Test".into(),
                orbital_position: Some(19.2),
                network_id: 1,
                streams: vec![a, b],
            },
            NifNetwork {
                actual: false,
                ty: "Satellite".into(),
                name: "Other".into(),
                provider_name: "Other Op".into(),
                orbital_position: Some(-13.0),
                network_id: 318,
                streams: vec![c],
            },
        ],
    };
    let sif = Sif {
        version: "2024-09-01T10:00:00Z".into(),
        provider_name: "RustyAirSDR Test".into(),
        streams: vec![SifStream {
            network_id: 1,
            carrier_id: 1021,
            link_id: 0,
            service_id: 0,
            uris: vec![
                "https://dvb.gw/test.example/list.xml".into(),
                "https://dvb.gw/test.example/one.mpd".into(),
            ],
            applications: vec!["https://dvb.gw/test.example/app.xml".into()],
        }],
    };
    let list = DvbiServiceList {
        name: "Test FTA".into(),
        provider: "RustyAirSDR Test".into(),
        version: "1".into(),
        services: (1..=2)
            .map(|i| DvbiService {
                unique_id: format!("tag:test.example,2024:svc{i}"),
                name: if i == 1 { "Test One HD" } else { "Test Two" }.into(),
                display_name: if i == 1 { "Test One HD" } else { "Test Two" }.into(),
                provider: "Test Provider".into(),
                source_type: "urn:dvb:metadata:source:dvb-dash".into(),
                uri: format!(
                    "https://dvb.gw/test.example/{}.mpd",
                    if i == 1 { "one" } else { "two" }
                ),
                service_type: "urn:dvb:metadata:cs:ServiceTypeCS:2019:linear".into(),
            })
            .collect(),
    };
    let cfg = GwSession {
        protocol: "FLUTE".into(),
        source: dotted(CFG_SOURCE),
        group: dotted(CFG_GROUP),
        port: CFG_PORT,
        tsi: Some(1),
        max_bitrate: 200_000,
        gateway_config: true,
    };
    let med = GwSession {
        protocol: "FLUTE".into(),
        source: dotted(MEDIA_SOURCE),
        group: dotted(MEDIA_GROUP),
        port: MEDIA_PORT,
        tsi: Some(2),
        max_bitrate: 3_000_000,
        gateway_config: false,
    };
    let bootstrap = GatewayConfig {
        sessions: vec![cfg.clone()],
    };
    let config = GatewayConfig {
        sessions: vec![cfg, med],
    };
    let file = |v: &Vec<AlcFile>, loc: &str, ty: &str, data: Vec<u8>, e: u32, b: u32| AlcFile {
        location: loc.into(),
        ty: ty.into(),
        toi: v.len() as u64 + 1,
        data,
        e,
        b,
        md5: true,
    };
    let mut announce = Vec::new();
    for (loc, ty, data) in [
        (
            "urn:dvb:metadata:cs:NativeIPMulticastTransportObjectTypeCS:2023:bootstrap",
            TYPE_GATEWAY_CONFIG,
            build_gateway_config(&bootstrap),
        ),
        (
            "urn:dvb:metadata:nativeip:NetworkInformationFile",
            TYPE_NIF,
            build_nif(&nif),
        ),
        (
            "urn:dvb:metadata:nativeip:ServiceInformationFile",
            TYPE_SIF,
            build_sif(&sif),
        ),
        (
            "https://dvb.gw/test.example/list.xml",
            TYPE_SERVICE_LIST,
            build_service_list(&list),
        ),
    ] {
        let f = file(&announce, loc, ty, data.into_bytes(), 0, 0);
        announce.push(f);
    }
    let mut config_files = Vec::new();
    let f = file(
        &config_files,
        "urn:dvb:metadata:cs:MulticastTransportObjectTypeCS:2021:gateway-configuration",
        TYPE_GATEWAY_CONFIG,
        build_gateway_config(&config).into_bytes(),
        0,
        0,
    );
    config_files.push(f);
    let mut media_files = Vec::new();
    let f = file(
        &media_files,
        "https://dvb.gw/test.example/one.mpd",
        "application/dash+xml",
        b"<?xml version=\"1.0\"?>\n<MPD xmlns=\"urn:mpeg:dash:schema:mpd:2011\" type=\"dynamic\" profiles=\"urn:dvb:dash:profile:dvb-dash:2014\"><Period id=\"1\"><AdaptationSet mimeType=\"video/mp4\"/></Period></MPD>\n".to_vec(),
        0,
        0,
    );
    media_files.push(f);
    let f = file(
        &media_files,
        "https://dvb.gw/test.example/one/init.mp4",
        "video/mp4",
        noise_bytes(6100, 11),
        0,
        0,
    );
    media_files.push(f);
    // three source blocks
    let f = file(
        &media_files,
        "https://dvb.gw/test.example/one/seg1.m4s",
        "video/mp4",
        noise_bytes(26000, 12),
        1000,
        9,
    );
    media_files.push(f);
    NipTestStream {
        nif,
        sif,
        list,
        bootstrap,
        config,
        announce,
        config_files,
        media_files,
    }
}
