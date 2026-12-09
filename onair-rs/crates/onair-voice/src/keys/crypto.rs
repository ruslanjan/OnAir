// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Hytera Basic and Enhanced Privacy follow the open-source decoder DSD-FME
// (github.com/lwvmobile/dsd-fme, ISC licence, "Copyright (C) 2010 DSD
// Author" and the DSD-FME authors); checked only against that algorithm.

use super::*;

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
