// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
