// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The signalling documents of the DVB-NIP announcement channel (ETSI TS 103 876 clause 8): Network Information File,
//! Service Information File, DVB-I service lists (ETSI TS 103 770) and the multicast gateway configuration of DVB-MABR
//! (ETSI TS 103 769 clause 10). Parsers read the elements the standard defines (names matched without case and without
//! namespace prefixes); writers produce documents of the same shape for tests.

use roxmltree::{Document, Node};

pub const TYPE_GATEWAY_CONFIG: &str = "application/xml+dvb-mabr-session-configuration";
pub const TYPE_NIF: &str = "application/xml+dvb-nip-nif";
pub const TYPE_SIF: &str = "application/xml+dvb-nip-sif";
pub const TYPE_SERVICE_LIST: &str = "application/vnd.dvb.dvbisl+xml";
pub const TYPE_SLEP: &str = "application/xml+dvb-i-slep";

#[derive(Clone, Debug, Default, PartialEq)]
pub struct NifStream {
    /// "GSE-Lite", "TS".
    pub link_layer: String,
    pub provider_name: String,
    pub carrier_id: i64,
    pub link_id: i64,
    pub service_id: i64,
    pub bootstrap: bool,
    pub bootstrap_type: String,
    pub bootstrap_status: String,
    /// DVBS2X_NIPDeliveryParameters.
    pub s2x: bool,
    pub frequency_khz: f64,
    pub polarization: String,
    pub modulation: String,
    pub fec: String,
    pub receiver_profiles: String,
    pub s2x_mode: String,
    pub roll_off: f64,
    pub symbol_rate_ks: f64,
    pub isi: i64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct NifNetwork {
    /// ActualBroadcastNetwork (the one being received) or OtherBroadcastNetwork.
    pub actual: bool,
    pub ty: String,
    pub name: String,
    pub provider_name: String,
    /// Degrees, west negative.
    pub orbital_position: Option<f64>,
    pub network_id: i64,
    pub streams: Vec<NifStream>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Nif {
    pub version: String,
    pub ty: String,
    pub networks: Vec<NifNetwork>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SifStream {
    pub network_id: i64,
    pub carrier_id: i64,
    pub link_id: i64,
    pub service_id: i64,
    /// Service lists, manifests, content guides.
    pub uris: Vec<String>,
    pub applications: Vec<String>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sif {
    pub version: String,
    pub provider_name: String,
    pub streams: Vec<SifStream>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct DvbiService {
    pub unique_id: String,
    pub name: String,
    pub provider: String,
    pub display_name: String,
    pub source_type: String,
    pub uri: String,
    pub service_type: String,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct DvbiServiceList {
    pub name: String,
    pub provider: String,
    pub version: String,
    pub services: Vec<DvbiService>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct GwSession {
    /// "FLUTE" or "ROUTE".
    pub protocol: String,
    pub source: String,
    pub group: String,
    pub port: u16,
    pub tsi: Option<u64>,
    pub max_bitrate: u64,
    /// The session that carries the gateway configuration (the others carry media).
    pub gateway_config: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct GatewayConfig {
    pub sessions: Vec<GwSession>,
}

const MAX_ITEMS: usize = 4096;

fn is(n: &Node, name: &str) -> bool {
    n.is_element() && n.tag_name().name().eq_ignore_ascii_case(name)
}
fn child<'a, 'i>(n: Node<'a, 'i>, name: &str) -> Option<Node<'a, 'i>> {
    n.children().find(|c| is(c, name))
}
fn children<'a, 'i>(n: Node<'a, 'i>, name: &'a str) -> impl Iterator<Item = Node<'a, 'i>> + 'a {
    n.children().filter(move |c| is(c, name)).take(MAX_ITEMS)
}
fn text_of(n: Node) -> String {
    n.descendants()
        .filter(|d| d.is_text())
        .filter_map(|d| d.text())
        .collect::<String>()
        .trim()
        .to_string()
}
fn text(n: Node, name: &str) -> String {
    child(n, name).map(text_of).unwrap_or_default()
}
fn int_of(s: &str) -> i64 {
    s.trim().parse().unwrap_or(-1)
}
fn dbl_of(s: &str) -> f64 {
    s.trim()
        .parse()
        .ok()
        .filter(|v: &f64| v.is_finite())
        .unwrap_or(0.0)
}
fn esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
fn el(name: &str, v: &str) -> String {
    if v.is_empty() {
        String::new()
    } else {
        format!("<{name}>{}</{name}>\n", esc(v))
    }
}
fn eli(name: &str, v: i64) -> String {
    if v < 0 {
        String::new()
    } else {
        format!("<{name}>{v}</{name}>\n")
    }
}

fn root_named<'a>(doc: &'a Document, name: &str) -> Option<Node<'a, 'a>> {
    let r = doc.root_element();
    r.tag_name().name().eq_ignore_ascii_case(name).then_some(r)
}

fn parse_stream(s: Node) -> NifStream {
    let mut o = NifStream {
        link_layer: text(s, "LinkLayerFormat"),
        provider_name: text(s, "NIPStreamProviderName"),
        carrier_id: int_of(&text(s, "NIPCarrierID")),
        link_id: int_of(&text(s, "NIPLinkID")),
        service_id: int_of(&text(s, "NIPServiceID")),
        isi: -1,
        ..Default::default()
    };
    if let Some(b) = child(s, "BootstrapStream") {
        o.bootstrap = true;
        o.bootstrap_type = text(b, "BootstrapType");
        o.bootstrap_status = text(b, "Status");
    }
    let d = match child(s, "DVBS2X_NIPDeliveryParameters") {
        Some(d) => {
            o.s2x = true;
            Some(d)
        }
        None => child(s, "DVBS2_NIPDeliveryParameters"),
    };
    let Some(d) = d else { return o };
    o.frequency_khz = dbl_of(&text(d, "Frequency"));
    o.polarization = text(d, "Polarization");
    o.modulation = text(d, "Modulation_Type");
    o.roll_off = dbl_of(&text(d, "Roll_off"));
    o.symbol_rate_ks = dbl_of(&text(d, "SymbolRate"));
    o.fec = text(d, "FEC");
    o.receiver_profiles = text(d, "receiver_profiles");
    o.s2x_mode = text(d, "S2X_mode");
    o.isi = int_of(&text(d, "input_stream_identifier"));
    o
}

pub fn parse_nif(xml: &str) -> Option<Nif> {
    let doc = Document::parse(xml).ok()?;
    let r = root_named(&doc, "NetworkInformationFile")?;
    let mut out = Nif {
        version: text(r, "VersionUpdate"),
        ty: text(r, "NIFType"),
        networks: Vec::new(),
    };
    for n in r.children().filter(|n| n.is_element()).take(MAX_ITEMS) {
        let actual = is(&n, "ActualBroadcastNetwork");
        if !actual && !is(&n, "OtherBroadcastNetwork") {
            continue;
        }
        let mut w = NifNetwork {
            actual,
            ty: text(n, "NetworkType"),
            name: text(n, "NetworkName"),
            provider_name: text(n, "NIPNetworkProviderName"),
            network_id: int_of(&text(n, "NIPNetworkID")),
            ..Default::default()
        };
        if let Some(p) = child(n, "SatellitePosition") {
            let o = text(p, "OrbitalPosition");
            if !o.is_empty() {
                let mut v = dbl_of(&o);
                if text(p, "West_East_flag").eq_ignore_ascii_case("west") {
                    v = -v;
                }
                w.orbital_position = Some(v);
            }
        }
        w.streams = children(n, "NIPStream").map(parse_stream).collect();
        out.networks.push(w);
    }
    Some(out)
}

fn fmt(v: f64) -> String {
    let s = format!("{v:.6}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

pub fn build_nif(n: &Nif) -> String {
    let mut o = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<NetworkInformationFile xmlns=\"urn:dvb:metadata:nativeip:2023\" xmlns:tva=\"urn:tva:metadata:2019\">\n",
    );
    o += &el("VersionUpdate", &n.version);
    o += &el("NIFType", &n.ty);
    for w in &n.networks {
        let tag = if w.actual {
            "ActualBroadcastNetwork"
        } else {
            "OtherBroadcastNetwork"
        };
        o += &format!("<{tag}>\n");
        o += &el("NetworkType", &w.ty);
        o += &el("NetworkName", &w.name);
        o += &el("NIPNetworkProviderName", &w.provider_name);
        if let Some(p) = w.orbital_position {
            o += &format!(
                "<SatellitePosition>\n<OrbitalPosition>{:05.1}</OrbitalPosition>\n<West_East_flag>{}</West_East_flag>\n</SatellitePosition>\n",
                p.abs(),
                if p < 0.0 { "West" } else { "East" }
            );
        }
        o += &eli("NIPNetworkID", w.network_id);
        for s in &w.streams {
            o += "<NIPStream>\n";
            o += &el("LinkLayerFormat", &s.link_layer);
            o += &el("NIPStreamProviderName", &s.provider_name);
            o += &eli("NIPCarrierID", s.carrier_id);
            o += &eli("NIPLinkID", s.link_id);
            o += &eli("NIPServiceID", s.service_id);
            if s.bootstrap {
                o += "<BootstrapStream>\n";
                o += &el("BootstrapType", &s.bootstrap_type);
                o += &el("Status", &s.bootstrap_status);
                o += "</BootstrapStream>\n";
            }
            let t = if s.s2x {
                "DVBS2X_NIPDeliveryParameters"
            } else {
                "DVBS2_NIPDeliveryParameters"
            };
            o += &format!("<{t}>\n");
            o += &el("receiver_profiles", &s.receiver_profiles);
            o += &el("S2X_mode", &s.s2x_mode);
            if s.frequency_khz > 0.0 {
                o += &el("Frequency", &fmt(s.frequency_khz));
            }
            o += &el("Polarization", &s.polarization);
            o += &el("Modulation_Type", &s.modulation);
            if s.roll_off > 0.0 {
                o += &el("Roll_off", &fmt(s.roll_off));
            }
            if s.symbol_rate_ks > 0.0 {
                o += &el("SymbolRate", &fmt(s.symbol_rate_ks));
            }
            o += &el("FEC", &s.fec);
            o += &eli("input_stream_identifier", s.isi);
            o += &format!("</{t}>\n</NIPStream>\n");
        }
        o += &format!("</{tag}>\n");
    }
    o + "</NetworkInformationFile>\n"
}

pub fn parse_sif(xml: &str) -> Option<Sif> {
    let doc = Document::parse(xml).ok()?;
    let r = root_named(&doc, "ServiceInformationFile")?;
    let mut out = Sif {
        version: text(r, "VersionUpdate"),
        provider_name: text(r, "NIPNetworkProviderName"),
        streams: Vec::new(),
    };
    for b in children(r, "BroadcastMediaStream") {
        let mut s = SifStream {
            network_id: int_of(&text(b, "NIPNetworkID")),
            carrier_id: int_of(&text(b, "NIPCarrierID")),
            link_id: int_of(&text(b, "NIPLinkID")),
            service_id: int_of(&text(b, "NIPServiceID")),
            ..Default::default()
        };
        if let Some(m) = child(b, "BroadcastMedia") {
            s.uris = children(m, "URI").map(text_of).collect();
            s.applications = children(m, "InteractiveApplications")
                .map(|a| text(a, "ApplicationURI"))
                .filter(|u| !u.is_empty())
                .collect();
        }
        out.streams.push(s);
    }
    Some(out)
}

pub fn build_sif(s: &Sif) -> String {
    let mut o = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<ServiceInformationFile xmlns=\"urn:dvb:metadata:nativeip:2023\">\n",
    );
    o += &el("VersionUpdate", &s.version);
    o += &el("NIPNetworkProviderName", &s.provider_name);
    for b in &s.streams {
        o += "<BroadcastMediaStream>\n";
        o += &eli("NIPNetworkID", b.network_id);
        o += &eli("NIPCarrierID", b.carrier_id);
        o += &eli("NIPLinkID", b.link_id);
        o += &eli("NIPServiceID", b.service_id);
        o += "<BroadcastMedia>\n";
        for u in &b.uris {
            o += &el("URI", u);
        }
        for a in &b.applications {
            o += &format!(
                "<InteractiveApplications>\n{}</InteractiveApplications>\n",
                el("ApplicationURI", a)
            );
        }
        o += "</BroadcastMedia>\n</BroadcastMediaStream>\n";
    }
    o + "</ServiceInformationFile>\n"
}

pub fn parse_service_list(xml: &str) -> Option<DvbiServiceList> {
    let doc = Document::parse(xml).ok()?;
    let r = root_named(&doc, "ServiceList")?;
    let mut out = DvbiServiceList {
        name: text(r, "Name"),
        provider: text(r, "ProviderName"),
        version: r.attribute("version").unwrap_or("").into(),
        services: Vec::new(),
    };
    for s in children(r, "Service") {
        let mut x = DvbiService {
            unique_id: text(s, "UniqueIdentifier"),
            name: text(s, "ServiceName"),
            provider: text(s, "ProviderName"),
            ..Default::default()
        };
        if let Some(t) = child(s, "ServiceType") {
            x.service_type = t.attribute("href").unwrap_or("").into();
        }
        if let Some(i) = child(s, "ServiceInstance") {
            x.display_name = text(i, "DisplayName");
            x.source_type = text(i, "SourceType");
            if let Some(u) =
                child(i, "DASHDeliveryParameters").and_then(|d| child(d, "UriBasedLocation"))
            {
                x.uri = text(u, "URI");
            }
            if x.name.is_empty() {
                x.name = text(i, "ServiceName");
            }
        }
        if x.name.is_empty() {
            x.name = x.display_name.clone();
        }
        out.services.push(x);
    }
    Some(out)
}

pub fn build_service_list(l: &DvbiServiceList) -> String {
    let mut o = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<ServiceList xmlns=\"urn:dvb:metadata:servicediscovery:2019\" xmlns:tva=\"urn:tva:metadata:2019\"",
    );
    if !l.version.is_empty() {
        o += &format!(" version=\"{}\"", esc(&l.version));
    }
    o += ">\n";
    o += &el("Name", &l.name);
    o += &el("ProviderName", &l.provider);
    for s in &l.services {
        o += "<Service version=\"1\">\n";
        o += &el("UniqueIdentifier", &s.unique_id);
        o += "<ServiceInstance priority=\"1\">\n";
        o += &el("DisplayName", &s.display_name);
        o += &el("SourceType", &s.source_type);
        if !s.uri.is_empty() {
            o += &format!(
                "<DASHDeliveryParameters>\n<UriBasedLocation contentType=\"application/dash+xml\">\n{}</UriBasedLocation>\n</DASHDeliveryParameters>\n",
                el("URI", &s.uri)
            );
        }
        o += "</ServiceInstance>\n";
        o += &el("ServiceName", &s.name);
        o += &el("ProviderName", &s.provider);
        if !s.service_type.is_empty() {
            o += &format!("<ServiceType href=\"{}\"/>\n", esc(&s.service_type));
        }
        o += "</Service>\n";
    }
    o + "</ServiceList>\n"
}

pub fn parse_gateway_config(xml: &str) -> Option<GatewayConfig> {
    let doc = Document::parse(xml).ok()?;
    let r = root_named(&doc, "MulticastGatewayConfiguration")?;
    let mut out = GatewayConfig::default();
    for t in r.children().filter(|n| n.is_element()).take(MAX_ITEMS) {
        let l = t.tag_name().name().to_ascii_lowercase();
        if !l.contains("transportsession") {
            continue;
        }
        let mut s = GwSession {
            gateway_config: l.contains("gatewayconfiguration"),
            ..Default::default()
        };
        if let Some(p) = child(t, "TransportProtocol") {
            let id = p.attribute("protocolIdentifier").unwrap_or("");
            s.protocol = id.rsplit(':').next().unwrap_or("").into();
        }
        if let Some(e) = child(t, "EndpointAddress") {
            s.source = text(e, "NetworkSourceAddress");
            s.group = text(e, "NetworkDestinationGroupAddress");
            s.port = text(e, "TransportDestinationPort").parse().unwrap_or(0);
            // the standard's spelling first
            let mut id = text(e, "MediaTransportSessionIdentfier");
            if id.is_empty() {
                id = text(e, "MediaTransportSessionIdentifier");
            }
            s.tsi = id.parse().ok();
        }
        if let Some(b) = child(t, "BitRate") {
            s.max_bitrate = b
                .attribute("maximum")
                .and_then(|v| v.parse().ok())
                .unwrap_or(0);
        }
        if !s.group.is_empty() {
            out.sessions.push(s);
        }
    }
    Some(out)
}

pub fn build_gateway_config(g: &GatewayConfig) -> String {
    let mut o = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<MulticastGatewayConfiguration xmlns=\"urn:dvb:metadata:MulticastSessionConfiguration:2019\" validityPeriod=\"P1D\">\n",
    );
    for s in &g.sessions {
        let tag = if s.gateway_config {
            "MulticastGatewayConfigurationTransportSession"
        } else {
            "MulticastTransportSession"
        };
        o += &format!(
            "<{tag}>\n<TransportProtocol protocolIdentifier=\"urn:dvb:metadata:cs:MulticastTransportProtocolCS:2019:{}\" protocolVersion=\"1\"/>\n<EndpointAddress>\n",
            esc(&s.protocol)
        );
        o += &el("NetworkSourceAddress", &s.source);
        o += &el("NetworkDestinationGroupAddress", &s.group);
        o += &eli("TransportDestinationPort", s.port as i64);
        if let Some(t) = s.tsi {
            o += &format!("<MediaTransportSessionIdentfier>{t}</MediaTransportSessionIdentfier>\n");
        }
        o += "</EndpointAddress>\n";
        if s.max_bitrate > 0 {
            o += &format!("<BitRate maximum=\"{}\"/>\n", s.max_bitrate);
        }
        o += &format!("</{tag}>\n");
    }
    o + "</MulticastGatewayConfiguration>\n"
}

/// What kind of document it is, from the root element: "nif", "sif", "servicelist", "gateway", "slep" or "".
pub fn document_kind(xml: &str) -> &'static str {
    let Ok(doc) = Document::parse(xml) else {
        return "";
    };
    let l = doc.root_element().tag_name().name().to_ascii_lowercase();
    match l.as_str() {
        "networkinformationfile" => "nif",
        "serviceinformationfile" => "sif",
        "servicelist" => "servicelist",
        "multicastgatewayconfiguration" => "gateway",
        "servicelistentrypoints" => "slep",
        _ => "",
    }
}
