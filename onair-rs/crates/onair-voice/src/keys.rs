// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice keys (port of the C++ `voicekeys`): the decryption keys the USER
//! imports so OnAir can listen to digital-voice channels the user is
//! authorised to hear, the per-call key choice, and the cipher primitives
//! with public specifications.
//!
//! The legal contract of the C++ stays:
//! * Nothing is decrypted by default: only a call that matches a key the
//!   user loaded, and only after the user accepted the notice.
//! * No key search, recovery or brute force. The only "trial" is the
//!   user's own enabled list, in stored order, for a call that carries no
//!   key id.
//! * Keys stay local; they are never logged (`VoiceKey` does not print the
//!   key in `Debug`).
//! * Restricted algorithms (TETRA TEA1-4) are not here.
//!
//! Hytera Basic and Enhanced Privacy follow the open-source decoder DSD-FME
//! (github.com/lwvmobile/dsd-fme, ISC licence, "Copyright (C) 2010 DSD
//! Author" and the DSD-FME authors); checked only against that algorithm.

use aes::cipher::{Block, BlockCipherEncrypt, KeyInit};
use std::sync::Mutex;

/// The protocol a key is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Protocol {
    #[default]
    Any,
    Dmr,
    P25,
    Nxdn,
    Dpmr,
    Zigbee,
    ZWave,
    WiSun,
    WMBus,
    LoRaWan,
    EspNow,
    Thread,
    Meshtastic,
    MeshCore,
}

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

/// The cipher families OnAir can apply with a user key (public ones only).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Algorithm {
    #[default]
    None,
    /// RC4 / ARCFOUR keystream (P25 ADP).
    Rc4,
    /// Single DES in OFB (P25 DES-OFB).
    DesOfb,
    Aes128Ofb,
    Aes256Ofb,
    /// 15-bit LFSR scrambler (NXDN, dPMR).
    Scrambler,
    /// Hytera Basic Privacy (DMR; not an ETSI standard).
    HyteraBp,
    /// The user's own mesh node private key.
    MeshPrivKey,
    /// Hytera Enhanced Privacy (DMR; not an ETSI standard).
    HyteraEnhanced,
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

/// One user key. Association fields are optional (None: not used to match).
#[derive(Clone, PartialEq, Default)]
pub struct VoiceKey {
    pub name: String,
    pub protocol: Protocol,
    pub algorithm: Algorithm,
    pub key: Vec<u8>,
    pub enabled: bool,
    pub key_id: Option<i64>,
    pub alg_id: Option<i64>,
    pub talkgroup: Option<i64>,
    pub unit_id: Option<i64>,
    pub nac: Option<i64>,
    pub colour_code: Option<i64>,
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

/// The call's identifying fields, as much as the receiver knows.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CallKeyInfo {
    pub protocol: Protocol,
    pub key_id: Option<i64>,
    pub alg_id: Option<i64>,
    pub nac: Option<i64>,
    pub colour_code: Option<i64>,
    pub talkgroup: Option<i64>,
    pub unit_id: Option<i64>,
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

/// The user's keys. Thread-safe; receivers only read.
#[derive(Debug, Default)]
pub struct KeyStore {
    inner: Mutex<(Vec<VoiceKey>, bool)>,
}

impl KeyStore {
    pub fn new() -> KeyStore {
        KeyStore::default()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, (Vec<VoiceKey>, bool)> {
        self.inner.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Decryption stays off until the user accepts the notice.
    pub fn legal_accepted(&self) -> bool {
        self.lock().1
    }
    pub fn set_legal_accepted(&self, v: bool) {
        self.lock().1 = v;
    }
    pub fn list(&self) -> Vec<VoiceKey> {
        self.lock().0.clone()
    }
    pub fn len(&self) -> usize {
        self.lock().0.len()
    }
    pub fn is_empty(&self) -> bool {
        self.lock().0.is_empty()
    }
    pub fn add(&self, k: VoiceKey) -> usize {
        let mut g = self.lock();
        g.0.push(k);
        g.0.len() - 1
    }
    pub fn update(&self, i: usize, k: VoiceKey) -> bool {
        match self.lock().0.get_mut(i) {
            Some(e) => {
                *e = k;
                true
            }
            None => false,
        }
    }
    pub fn remove(&self, i: usize) -> bool {
        let mut g = self.lock();
        if i < g.0.len() {
            g.0.remove(i);
            true
        } else {
            false
        }
    }
    pub fn clear(&self) {
        self.lock().0.clear();
    }
    pub fn set_all(&self, keys: Vec<VoiceKey>) {
        self.lock().0 = keys;
    }

    /// Adds the keys of a CSV text; returns the count and the errors.
    pub fn import_csv(&self, text: &str) -> (usize, Vec<String>) {
        let (keys, errors) = parse_csv(text);
        let n = keys.len();
        self.lock().0.extend(keys);
        (n, errors)
    }

    pub fn export_csv(&self) -> String {
        let opt = |v: Option<i64>| v.map(|v| v.to_string()).unwrap_or_default();
        let mut o =
            String::from("name,protocol,algorithm,key,keyid,algid,talkgroup,unit,nac,cc,enabled\n");
        for k in &self.lock().0 {
            o += &format!(
                "\"{}\",{},{},{},{},{},{},{},{},{},{}\n",
                k.name.replace('"', ""),
                k.protocol.name(),
                k.algorithm.name(),
                k.key_hex(),
                opt(k.key_id),
                opt(k.alg_id),
                opt(k.talkgroup),
                opt(k.unit_id),
                opt(k.nac),
                opt(k.colour_code),
                u8::from(k.enabled)
            );
        }
        o
    }

    /// The keys to try for this call: the enabled keys whose association
    /// matches; else, when the call names no key id and `allow_trial`, the
    /// user's enabled list for the protocol in stored order. Nothing when
    /// the notice is not accepted.
    pub fn candidates(&self, info: &CallKeyInfo, allow_trial: bool) -> Vec<VoiceKey> {
        let g = self.lock();
        if !g.1 {
            return Vec::new();
        }
        let proto_ok = |k: &VoiceKey| {
            k.protocol == Protocol::Any
                || info.protocol == Protocol::Any
                || k.protocol == info.protocol
        };
        let ok = |key: Option<i64>, call: Option<i64>| match (key, call) {
            (Some(a), Some(b)) => a == b,
            _ => true,
        };
        let has_id = info.key_id.is_some();
        let mut out: Vec<VoiceKey> =
            g.0.iter()
                .filter(|k| k.enabled && proto_ok(k))
                .filter(|k| {
                    ok(k.key_id, info.key_id)
                        && ok(k.alg_id, info.alg_id)
                        && ok(k.nac, info.nac)
                        && ok(k.colour_code, info.colour_code)
                        && ok(k.talkgroup, info.talkgroup)
                        && ok(k.unit_id, info.unit_id)
                })
                // a call with a key id needs a key that names something
                .filter(|k| {
                    !has_id
                        || k.key_id.is_some()
                        || k.talkgroup.is_some()
                        || k.unit_id.is_some()
                        || k.nac.is_some()
                        || k.colour_code.is_some()
                })
                .cloned()
                .collect();
        if out.is_empty() && allow_trial && !has_id {
            out =
                g.0.iter()
                    .filter(|k| k.enabled && proto_ok(k))
                    .cloned()
                    .collect();
        }
        out
    }
}

// ---------------------------------------------------------------- ciphers

/// RC4 / ARCFOUR keystream.
#[derive(Clone)]
pub struct Rc4 {
    s: [u8; 256],
    i: u8,
    j: u8,
}

impl Rc4 {
    pub fn new(key: &[u8]) -> Rc4 {
        let mut s = [0u8; 256];
        for (i, v) in s.iter_mut().enumerate() {
            *v = i as u8;
        }
        if !key.is_empty() {
            let mut j = 0u8;
            for i in 0..256 {
                j = j.wrapping_add(s[i]).wrapping_add(key[i % key.len()]);
                s.swap(i, j as usize);
            }
        }
        Rc4 { s, i: 0, j: 0 }
    }
    pub fn next_byte(&mut self) -> u8 {
        self.i = self.i.wrapping_add(1);
        self.j = self.j.wrapping_add(self.s[self.i as usize]);
        self.s.swap(self.i as usize, self.j as usize);
        self.s[self.s[self.i as usize].wrapping_add(self.s[self.j as usize]) as usize]
    }
    pub fn discard(&mut self, n: usize) {
        for _ in 0..n {
            self.next_byte();
        }
    }
    pub fn keystream(&mut self, out: &mut [u8]) {
        for b in out {
            *b = self.next_byte();
        }
    }
}

fn ofb<C: BlockCipherEncrypt>(c: &C, iv: &[u8], out: &mut [u8]) -> bool {
    let Ok(mut b) = Block::<C>::try_from(iv) else {
        return false;
    };
    for chunk in out.chunks_mut(iv.len()) {
        c.encrypt_block(&mut b);
        chunk.copy_from_slice(&b[..chunk.len()]);
    }
    true
}

/// DES-OFB keystream (FIPS 46-3, SP 800-38A): an 8-byte key, an 8-byte IV.
pub fn des_ofb_keystream(key: &[u8], iv: &[u8], out: &mut [u8]) -> bool {
    match des::Des::new_from_slice(key) {
        Ok(c) if iv.len() == 8 => ofb(&c, iv, out),
        _ => false,
    }
}

/// AES-OFB keystream: a 16 or 32-byte key, a 16-byte IV.
pub fn aes_ofb_keystream(key: &[u8], iv: &[u8], out: &mut [u8]) -> bool {
    if iv.len() != 16 {
        return false;
    }
    match key.len() {
        16 => aes::Aes128::new_from_slice(key).is_ok_and(|c| ofb(&c, iv, out)),
        32 => aes::Aes256::new_from_slice(key).is_ok_and(|c| ofb(&c, iv, out)),
        _ => false,
    }
}

/// The 15-bit scrambler (x^15 + x^14 + 1) of NXDN and dPMR.
#[derive(Debug, Clone, Copy)]
pub struct Lfsr15 {
    st: u16,
}

impl Lfsr15 {
    /// A zero seed is forced to 1 so it never locks up.
    pub fn new(seed: u16) -> Lfsr15 {
        let st = seed & 0x7FFF;
        Lfsr15 {
            st: if st == 0 { 1 } else { st },
        }
    }
    pub fn next_bit(&mut self) -> u8 {
        let out = (self.st & 1) as u8;
        let fb = (self.st ^ (self.st >> 1)) & 1;
        self.st = (self.st >> 1) | (fb << 14);
        out
    }
    pub fn keystream_bits(&mut self, bits: &mut [u8]) {
        for b in bits {
            *b = self.next_bit();
        }
    }
}

/// XOR a bit keystream (one bit per byte) into bits.
pub fn xor_bits(data: &mut [u8], ks: &[u8]) {
    for (d, k) in data.iter_mut().zip(ks) {
        *d ^= k & 1;
    }
}

pub fn xor_bytes(data: &mut [u8], ks: &[u8]) {
    for (d, k) in data.iter_mut().zip(ks) {
        *d ^= k;
    }
}

// ---------------------------------------------------------------- Hytera

pub const HYTERA_FRAMES_PER_SUPERFRAME: usize = 18;
const SILENCE56: u64 = 0x00F8_01A9_9F8C_E080; // AMBE+2 silence vector (49 bits used)

/// The 49 bits are the AMBE+2 silence frame (never encrypted).
pub fn hytera_is_silence(b: &[u8; 49]) -> bool {
    (0..49).all(|i| b[i] == ((SILENCE56 >> (55 - i)) & 1) as u8)
}

/// The all-zero style frame (bits 24..44 zero).
pub fn hytera_is_zero_frame(b: &[u8; 49]) -> bool {
    b[24..44].iter().all(|&x| x == 0)
}

/// Hytera Basic Privacy: frame `k` of the superframe uses bits
/// [49k, 49k+49) of the repeated key bits.
pub fn hytera_bp_frame_keystream(key: &[u8], frame: usize) -> Option<[u8; 49]> {
    if ![5, 16, 32].contains(&key.len()) || frame >= HYTERA_FRAMES_PER_SUPERFRAME {
        return None;
    }
    let nbits = key.len() * 8;
    let mut out = [0u8; 49];
    for (i, o) in out.iter_mut().enumerate() {
        let p = (frame * 49 + i) % nbits;
        *o = (key[p >> 3] >> (7 - (p & 7))) & 1;
    }
    Some(out)
}

/// Hytera Enhanced: RC4 over the 5-byte key gives 135 bytes, each xored
/// with key[i % 5] ^ mi[i % 5].
pub fn hytera_enhanced_keystream(key5: &[u8], mi: &[u8; 5]) -> Option<[u8; 135]> {
    if key5.len() != 5 {
        return None;
    }
    let mut r = [0u8; 135];
    Rc4::new(key5).keystream(&mut r);
    for (i, v) in r.iter_mut().enumerate() {
        *v ^= key5[i % 5] ^ mi[i % 5];
    }
    Some(r)
}

/// Which Hytera privacy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HyteraKind {
    Basic,
    Enhanced,
}

/// Per-call helper: feed the frames of a superframe in order.
pub struct HyteraDecryptor {
    kind: HyteraKind,
    key: Vec<u8>,
    ok: bool,
    mi: [u8; 5],
    ks: [u8; 135],
    frame: usize,
    bit_pos: usize,
}

impl HyteraDecryptor {
    pub fn new(kind: HyteraKind, key: &[u8]) -> HyteraDecryptor {
        let mut d = HyteraDecryptor {
            kind,
            key: key.to_vec(),
            ok: false,
            mi: [0; 5],
            ks: [0; 135],
            frame: 0,
            bit_pos: 0,
        };
        d.ok = match kind {
            HyteraKind::Basic => hytera_bp_frame_keystream(key, 0).is_some(),
            HyteraKind::Enhanced => match hytera_enhanced_keystream(key, &d.mi) {
                Some(k) => {
                    d.ks = k;
                    true
                }
                None => false,
            },
        };
        d
    }

    pub fn ok(&self) -> bool {
        self.ok
    }

    /// Enhanced only.
    pub fn set_message_indicator(&mut self, mi: [u8; 5]) {
        self.mi = mi;
        if self.kind == HyteraKind::Enhanced
            && self.ok
            && let Some(k) = hytera_enhanced_keystream(&self.key, &mi)
        {
            self.ks = k;
        }
        self.start_superframe();
    }

    pub fn start_superframe(&mut self) {
        self.frame = 0;
        self.bit_pos = 0;
    }

    /// XORs the key stream into the 49 bits unless the frame is silence;
    /// true when it was applied.
    pub fn apply_frame(&mut self, bits: &mut [u8; 49]) -> bool {
        if !self.ok {
            return false;
        }
        let f = self.frame.min(HYTERA_FRAMES_PER_SUPERFRAME - 1);
        self.frame += 1;
        if self.kind == HyteraKind::Basic {
            if hytera_is_silence(bits) {
                return false;
            }
            let Some(k) = hytera_bp_frame_keystream(&self.key, f) else {
                return false;
            };
            xor_bits(bits, &k);
            return true;
        }
        let start = self.bit_pos;
        self.bit_pos += 49; // silence and zero frames still use their bits
        if hytera_is_silence(bits) || hytera_is_zero_frame(bits) || start + 49 > 135 * 8 {
            return false;
        }
        for (i, b) in bits.iter_mut().enumerate() {
            let p = start + i;
            *b ^= (self.ks[p >> 3] >> (7 - (p & 7))) & 1;
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        parse_key_hex(Algorithm::Rc4, s).unwrap()
    }

    #[test]
    fn rc4_vectors() {
        let mut o = [0u8; 10];
        Rc4::new(b"Key").keystream(&mut o);
        assert_eq!(o.to_vec(), hex("EB9F7781B734CA72A719"));
        let mut o = [0u8; 6];
        Rc4::new(b"Wiki").keystream(&mut o);
        assert_eq!(o.to_vec(), hex("6044DB6D41B7"));
    }

    #[test]
    fn des_and_aes_vectors() {
        // FIPS 46-3 worked example: the first OFB block is E(IV)
        let mut o = [0u8; 8];
        assert!(des_ofb_keystream(
            &hex("133457799BBCDFF1"),
            &hex("0123456789ABCDEF"),
            &mut o
        ));
        assert_eq!(o.to_vec(), hex("85E813540F0AB405"));
        // FIPS 197 appendix C.1 and C.3
        let mut o = [0u8; 16];
        assert!(aes_ofb_keystream(
            &hex("000102030405060708090a0b0c0d0e0f"),
            &hex("00112233445566778899aabbccddeeff"),
            &mut o
        ));
        assert_eq!(o.to_vec(), hex("69c4e0d86a7b0430d8cdb78070b4c55a"));
        let k256 = hex("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f");
        let mut o = [0u8; 20];
        assert!(aes_ofb_keystream(
            &k256,
            &hex("00112233445566778899aabbccddeeff"),
            &mut o
        ));
        assert_eq!(o[..16].to_vec(), hex("8ea2b7ca516745bfeafc49904b496089"));
        assert!(!aes_ofb_keystream(&k256[..20], &[0; 16], &mut o));
        assert!(!des_ofb_keystream(&[0; 8], &[0; 7], &mut o));
    }

    #[test]
    fn lfsr_period() {
        let mut l = Lfsr15::new(0);
        let s0 = l.st;
        let mut n = 0;
        loop {
            l.next_bit();
            n += 1;
            if l.st == s0 {
                break;
            }
        }
        assert_eq!(n, 32767); // a maximal-length sequence
    }

    #[test]
    fn key_parsing() {
        assert!(parse_key_hex(Algorithm::DesOfb, "01 23:45 67 89 ab cd ef").is_ok());
        assert!(
            parse_key_hex(Algorithm::DesOfb, "0123")
                .unwrap_err()
                .contains("needs 8")
        );
        assert!(
            parse_key_hex(Algorithm::Rc4, "abc")
                .unwrap_err()
                .contains("odd")
        );
        assert!(
            parse_key_hex(Algorithm::Rc4, "zz")
                .unwrap_err()
                .contains("hex")
        );
        assert!(parse_key_hex(Algorithm::Scrambler, "8000").is_err());
        assert!(parse_key_hex(Algorithm::HyteraBp, "00112233").is_err());
        assert!(parse_key_hex(Algorithm::Rc4, "").is_err());
    }

    #[test]
    fn store_and_matching() {
        let s = KeyStore::new();
        let csv = "name,protocol,algorithm,key,keyid,algid,talkgroup,unit,nac,cc,enabled\n\
                   adp,P25,ADP,0102030405,0x10,0xAA,,,0x293,,1\n\
                   tg,DMR,hytera,0102030405,,,91,,,1,yes\n\
                   off,DMR,rc4,01,,,,,,,0\n\
                   bad,XYZ,rc4,01\n\
                   short,DMR\n";
        let (n, errs) = s.import_csv(csv);
        assert_eq!(n, 3);
        assert_eq!(errs.len(), 2);
        let p25 = CallKeyInfo {
            protocol: Protocol::P25,
            key_id: Some(0x10),
            nac: Some(0x293),
            ..Default::default()
        };
        assert!(s.candidates(&p25, true).is_empty()); // the notice is not accepted
        s.set_legal_accepted(true);
        assert_eq!(s.candidates(&p25, true)[0].name, "adp");
        let other = CallKeyInfo {
            key_id: Some(0x11),
            ..p25
        };
        assert!(s.candidates(&other, true).is_empty()); // no trial with a key id
        let dmr = CallKeyInfo {
            protocol: Protocol::Dmr,
            talkgroup: Some(91),
            colour_code: Some(1),
            ..Default::default()
        };
        assert_eq!(s.candidates(&dmr, true).len(), 1);
        let dmr2 = CallKeyInfo {
            protocol: Protocol::Dmr,
            talkgroup: Some(92),
            ..Default::default()
        };
        assert_eq!(s.candidates(&dmr2, false).len(), 0);
        assert_eq!(s.candidates(&dmr2, true)[0].name, "tg"); // the trial: the user's enabled DMR keys
        let out = s.export_csv();
        let (back, e) = parse_csv(&out);
        assert!(e.is_empty());
        assert_eq!(back, s.list());
        assert!(!format!("{:?}", back[0]).contains("0102030405"));
    }

    #[test]
    fn hytera() {
        let key = [0x12u8, 0x34, 0x56, 0x78, 0x9a];
        let k0 = hytera_bp_frame_keystream(&key, 0).unwrap();
        assert_eq!(&k0[..8], &[0, 0, 0, 1, 0, 0, 1, 0]);
        let k1 = hytera_bp_frame_keystream(&key, 1).unwrap();
        // bit 49 of the repeated 40-bit key is bit 9 of the key
        assert_eq!(k1[0], (key[1] >> 6) & 1);
        let mut d = HyteraDecryptor::new(HyteraKind::Basic, &key);
        let mut f = [0u8; 49];
        assert!(d.apply_frame(&mut f));
        assert_eq!(f, k0);
        let mut silence = [0u8; 49];
        for (i, b) in silence.iter_mut().enumerate() {
            *b = ((SILENCE56 >> (55 - i)) & 1) as u8;
        }
        assert!(!d.apply_frame(&mut silence));
        let mut e = HyteraDecryptor::new(HyteraKind::Enhanced, &key);
        e.set_message_indicator([1, 2, 3, 4, 5]);
        let ks = hytera_enhanced_keystream(&key, &[1, 2, 3, 4, 5]).unwrap();
        let mut f = [1u8; 49];
        assert!(e.apply_frame(&mut f));
        assert_eq!(f[0], 1 ^ (ks[0] >> 7));
        assert!(!HyteraDecryptor::new(HyteraKind::Enhanced, &[1, 2]).ok());
    }
}
