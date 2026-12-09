// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Protocol {
    pub fn name(self) -> &'static str {
        match self {
            Protocol::Any => "any",
            Protocol::Dmr => "DMR",
            Protocol::P25 => "P25",
            Protocol::Nxdn => "NXDN",
            Protocol::Dpmr => "dPMR",
            Protocol::Zigbee => "Zigbee",
            Protocol::ZWave => "Z-Wave",
            Protocol::WiSun => "Wi-SUN",
            Protocol::WMBus => "wM-Bus",
            Protocol::LoRaWan => "LoRaWAN",
            Protocol::EspNow => "ESP-NOW",
            Protocol::Thread => "Thread",
            Protocol::Meshtastic => "Meshtastic",
            Protocol::MeshCore => "MeshCore",
        }
    }

    pub fn from_name(s: &str) -> Option<Protocol> {
        Some(match s.trim().to_lowercase().as_str() {
            "" | "any" => Protocol::Any,
            "dmr" => Protocol::Dmr,
            "p25" => Protocol::P25,
            "nxdn" => Protocol::Nxdn,
            "dpmr" => Protocol::Dpmr,
            "zigbee" => Protocol::Zigbee,
            "z-wave" | "zwave" => Protocol::ZWave,
            "wi-sun" | "wisun" => Protocol::WiSun,
            "wm-bus" | "wmbus" => Protocol::WMBus,
            "lorawan" => Protocol::LoRaWan,
            "esp-now" | "espnow" => Protocol::EspNow,
            "thread" => Protocol::Thread,
            "meshtastic" => Protocol::Meshtastic,
            "meshcore" => Protocol::MeshCore,
            _ => return None,
        })
    }
}

impl Algorithm {
    pub fn name(self) -> &'static str {
        match self {
            Algorithm::None => "none",
            Algorithm::Rc4 => "RC4",
            Algorithm::DesOfb => "DES-OFB",
            Algorithm::Aes128Ofb => "AES-128-OFB",
            Algorithm::Aes256Ofb => "AES-256-OFB",
            Algorithm::Scrambler => "scrambler",
            Algorithm::HyteraBp => "Hytera-BP",
            Algorithm::MeshPrivKey => "mesh-private-key",
            Algorithm::HyteraEnhanced => "Hytera-Enhanced",
        }
    }

    pub fn from_name(s: &str) -> Option<Algorithm> {
        let t: String = s
            .chars()
            .filter(|c| !c.is_whitespace())
            .collect::<String>()
            .to_lowercase();
        Some(match t.as_str() {
            "rc4" | "arc4" | "adp" => Algorithm::Rc4,
            "des" | "des-ofb" | "desofb" => Algorithm::DesOfb,
            "aes128" | "aes-128" | "aes128-ofb" | "aes-128-ofb" => Algorithm::Aes128Ofb,
            "aes256" | "aes-256" | "aes256-ofb" | "aes-256-ofb" | "aes" => Algorithm::Aes256Ofb,
            "scrambler" | "lfsr" => Algorithm::Scrambler,
            "hytera-bp" | "hyterabp" | "hbp" | "hytera" => Algorithm::HyteraBp,
            "hytera-enhanced" | "hytera-ep" | "hyteraenhanced" | "hep" => Algorithm::HyteraEnhanced,
            "mesh-private-key" | "meshkey" => Algorithm::MeshPrivKey,
            "none" | "" => Algorithm::None,
            _ => return None,
        })
    }

    /// The exact key length in bytes (0: any non-empty, or checked apart).
    pub fn key_bytes(self) -> usize {
        match self {
            Algorithm::DesOfb => 8,
            Algorithm::Aes128Ofb => 16,
            Algorithm::Aes256Ofb => 32,
            Algorithm::Scrambler => 2,
            Algorithm::HyteraEnhanced => 5,
            _ => 0,
        }
    }
}

impl std::fmt::Debug for VoiceKey {
    /// Never prints the key material.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("VoiceKey")
            .field("name", &self.name)
            .field("protocol", &self.protocol)
            .field("algorithm", &self.algorithm)
            .field("key_bytes", &self.key.len())
            .field("enabled", &self.enabled)
            .finish_non_exhaustive()
    }
}

impl VoiceKey {
    /// The key as hex: only for the Keys window the user opened.
    pub fn key_hex(&self) -> String {
        self.key.iter().map(|b| format!("{b:02x}")).collect()
    }
}

/// Reads a hex key for an algorithm (spaces and ':' are ignored); a
/// plain-words error when it is wrong.
pub fn parse_key_hex(a: Algorithm, hex: &str) -> Result<Vec<u8>, String> {
    let digits: Vec<char> = hex
        .chars()
        .filter(|c| !matches!(c, ' ' | ':' | '\n' | '\t' | '\r'))
        .collect();
    if !digits.iter().all(|c| c.is_ascii_hexdigit()) {
        return Err("not valid hex (use only 0-9 and a-f)".into());
    }
    if digits.len() % 2 == 1 {
        return Err(format!(
            "an odd number of hex digits ({}): a key is whole bytes, two digits each",
            digits.len()
        ));
    }
    let out: Vec<u8> = digits
        .chunks(2)
        .map(|p| u8::from_str_radix(&p.iter().collect::<String>(), 16).unwrap_or(0))
        .collect();
    if out.is_empty() {
        return Err("the key is empty".into());
    }
    let need = a.key_bytes();
    if need > 0 && out.len() != need {
        return Err(format!(
            "{} needs {need} key bytes ({} hex digits), got {}",
            a.name(),
            need * 2,
            out.len()
        ));
    }
    if a == Algorithm::HyteraBp && ![5, 16, 32].contains(&out.len()) {
        return Err(format!(
            "Hytera-BP needs 5, 16 or 32 key bytes (10, 32 or 64 hex digits), got {}",
            out.len()
        ));
    }
    if a == Algorithm::MeshPrivKey && ![32, 64].contains(&out.len()) {
        return Err(format!(
            "a mesh node private key is 32 bytes (64 hex digits) or, MeshCore, 64 bytes (128 hex digits), got {}",
            out.len()
        ));
    }
    if a == Algorithm::Scrambler && out[0] & 0x80 != 0 {
        return Err("the scrambler seed is 15 bits: the first hex digit must be 0-7".into());
    }
    Ok(out)
}

fn split_csv_line(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut q = false;
    for c in line.chars() {
        match c {
            '"' => q = !q,
            ',' if !q => out.push(std::mem::take(&mut cur)),
            _ => cur.push(c),
        }
    }
    out.push(cur);
    out.into_iter().map(|f| f.trim().to_owned()).collect()
}

fn to_opt(s: &str) -> Option<i64> {
    let s = s.trim();
    if s.is_empty() {
        return None;
    }
    let v = if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        i64::from_str_radix(h, 16).ok()
    } else if s.len() > 1 && s.starts_with('0') {
        i64::from_str_radix(&s[1..], 8).ok()
    } else {
        s.parse().ok()
    };
    v.filter(|v| *v >= 0)
}

/// Parses key CSV (columns: name,protocol,algorithm,key,keyid,algid,
/// talkgroup,unit,nac,cc,enabled; header optional). Returns the keys and
/// one error per bad line. Never panics.
pub fn parse_csv(text: &str) -> (Vec<VoiceKey>, Vec<String>) {
    let mut keys = Vec::new();
    let mut errors = Vec::new();
    let mut header_checked = false;
    for (n, line) in text.lines().enumerate() {
        let line_no = n + 1;
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        let f = split_csv_line(line);
        if !header_checked {
            header_checked = true;
            if f[0].eq_ignore_ascii_case("name") {
                continue;
            }
        }
        if f.len() < 4 {
            errors.push(format!(
                "line {line_no}: need at least name,protocol,algorithm,key"
            ));
            continue;
        }
        let Some(protocol) = Protocol::from_name(&f[1]) else {
            errors.push(format!("line {line_no}: unknown protocol '{}'", f[1]));
            continue;
        };
        let Some(algorithm) = Algorithm::from_name(&f[2]) else {
            errors.push(format!("line {line_no}: unknown algorithm '{}'", f[2]));
            continue;
        };
        let key = match parse_key_hex(algorithm, &f[3]) {
            Ok(k) => k,
            Err(e) => {
                errors.push(format!("line {line_no}: {e}"));
                continue;
            }
        };
        let at = |i: usize| f.get(i).and_then(|s| to_opt(s));
        let enabled = f
            .get(10)
            .map(|e| !matches!(e.to_lowercase().as_str(), "0" | "no" | "false" | "off"))
            .unwrap_or(true);
        let name = if f[0].is_empty() {
            format!("{} key {}", protocol.name(), keys.len() + 1)
        } else {
            f[0].clone()
        };
        keys.push(VoiceKey {
            name,
            protocol,
            algorithm,
            key,
            enabled,
            key_id: at(4),
            alg_id: at(5),
            talkgroup: at(6),
            unit_id: at(7),
            nac: at(8),
            colour_code: at(9),
        });
    }
    (keys, errors)
}
