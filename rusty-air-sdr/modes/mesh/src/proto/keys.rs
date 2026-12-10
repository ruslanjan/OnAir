// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The keys and the Meshtastic and MeshCore packet decoders.

use super::*;

impl Keys {
    /// The published default keys: each Meshtastic preset name with the default key, the MeshCore Public channel.
    pub fn new() -> Self {
        let mt = MESHTASTIC_DEFAULT_CHANNELS
            .iter()
            .map(|n| MtChannel {
                name: (*n).to_owned(),
                key: tables::DEFAULT_PSK.to_vec(),
                hash: tables::channel_hash(n.as_bytes(), &tables::DEFAULT_PSK),
                user: false,
            })
            .collect();
        let mc = mc_channel("Public", &MESHCORE_PUBLIC).into_iter().collect();
        Keys { mt, mc }
    }

    pub fn clear_user(&mut self) {
        self.mt.retain(|c| !c.user);
        self.mc.retain(|c| !c.user);
    }

    /// A Meshtastic channel: key in base64 or hex, expanded as the firmware does (one byte N = default key + N - 1, 0 = none).
    pub fn add_meshtastic(&mut self, name: &str, psk: &str) -> bool {
        let Some(raw) = crypto::base64_decode(psk).or_else(|| crypto::hex_decode(psk)) else {
            return false;
        };
        let mut k = [0u8; 32];
        let Some(len) = tables::expand_psk(&raw, &mut k) else {
            return false;
        };
        let key = k[..len].to_vec();
        if self.mt.iter().any(|c| c.name == name && c.key == key) {
            return true;
        }
        if self.mt.len() >= 64 {
            return false;
        }
        let hash = tables::channel_hash(name.as_bytes(), &key);
        self.mt.push(MtChannel {
            name: name.to_owned(),
            key,
            hash,
            user: true,
        });
        true
    }

    /// A MeshCore channel: secret in hex (32 or 64 digits) or base64; a "#name" with no secret derives the key from the name.
    pub fn add_meshcore(&mut self, name: &str, secret: &str) -> bool {
        let raw = if secret.is_empty() && name.starts_with('#') {
            hashtag_secret(name).to_vec()
        } else {
            let t: String = secret.chars().filter(|c| *c != ' ' && *c != ':').collect();
            if t.len() == 32 || t.len() == 64 {
                match crypto::hex_decode(&t) {
                    Some(v) => v,
                    None => match crypto::base64_decode(&t) {
                        Some(v) => v,
                        None => return false,
                    },
                }
            } else {
                match crypto::base64_decode(&t) {
                    Some(v) => v,
                    None => return false,
                }
            }
        };
        let Some(mut c) = mc_channel(name, &raw) else {
            return false;
        };
        if let Some(e) = self
            .mc
            .iter_mut()
            .find(|e| e.hash == c.hash && e.secret == c.secret)
        {
            e.name = name.to_owned();
            return true;
        }
        if self.mc.len() >= 8192 {
            return false;
        }
        c.user = true;
        self.mc.push(c);
        true
    }

    pub fn meshcore_count(&self) -> usize {
        self.mc.len()
    }

    // ---------------------------------------------------------------- Meshtastic

    pub fn decode_meshtastic(&self, p: &[u8]) -> Packet {
        let mut r = Packet {
            hops: -1,
            ..Packet::default()
        };
        let Some(h) = meshtastic::parse_header(p) else {
            r.note = "too short for a Meshtastic header".into();
            return r;
        };
        let node_str = |v: u32| {
            if v == 0xFFFF_FFFF {
                "^all".to_owned()
            } else {
                format!("!{v:08x}")
            }
        };
        r.ok = true;
        r.from = node_str(h.from);
        r.to = node_str(h.to);
        r.packet_id = h.id;
        let hop_limit = (h.flags & 7) as i32;
        let hop_start = (h.flags >> 5) as i32;
        if hop_start > 0 && hop_start >= hop_limit {
            r.hops = hop_start - hop_limit;
        }
        r.channel = format!("0x{:02x}", h.channel);
        r.field("id", format!("{:08x}", h.id));
        r.field("hop limit", hop_limit);
        r.field("hop start", hop_start);
        if h.flags & 8 != 0 {
            r.field("want ack", "yes");
        }
        if h.flags & 0x10 != 0 {
            r.field("via MQTT", "yes");
        }
        if h.relay != 0 {
            r.field("relay", format!("{:02x}", h.relay));
        }
        let body = &p[16..];
        if body.is_empty() {
            r.kind = "EMPTY".into();
            r.note = "no payload".into();
            return r;
        }
        let mut hash_matched = false;
        let mut plain = vec![0u8; body.len()];
        for pass in 0..2 {
            for c in &self.mt {
                let matched = c.hash == h.channel;
                if (pass == 0) != matched {
                    continue;
                }
                hash_matched |= matched;
                plain.copy_from_slice(body);
                if !c.key.is_empty()
                    && !crypto::aes_ctr(&c.key, &crypto::meshtastic_nonce(h.id, h.from), &mut plain)
                {
                    continue;
                }
                let Some(data) = meshtastic::parse_data(&plain) else {
                    continue;
                };
                let ctx = meshtastic::Ctx {
                    from: h.from,
                    to: h.to,
                    hop_start,
                    hop_limit,
                    packet_id: h.id,
                };
                let d = meshtastic::decode_port(&data, &ctx);
                r.decrypted = true;
                let mut tn = rusty_air_sdr_mesh::abi::S64::default();
                tn.write(|w| meshtastic::port_name(w, data.portnum));
                r.kind = st(&tn);
                if matched {
                    r.channel = c.name.clone();
                } else {
                    r.note = format!(
                        "decrypted with the key of channel {} (header hash differs)",
                        c.name
                    );
                }
                r.detail = st(&d.detail);
                if let Some(m) = d.message {
                    r.messages.push(TextMsg::from_abi(&r.channel, &m));
                }
                if let Some(n) = d.node {
                    let u = NodeUpdate::from_abi(r.from.clone(), &n);
                    if let Some((la, lo, _)) = u.pos {
                        r.position = Some((la, lo));
                    }
                    r.nodes.push(u);
                }
                return r;
            }
        }
        r.kind = "ENCRYPTED".into();
        r.note = if h.channel == 0 && h.to != 0xFFFF_FFFF && !hash_matched {
            "encrypted (direct)".into()
        } else if hash_matched {
            "wrong key or damaged payload".into()
        } else {
            format!("unknown channel 0x{:02x}", h.channel)
        };
        r
    }

    // ---------------------------------------------------------------- MeshCore

    pub fn decode_meshcore(&self, p: &[u8]) -> Packet {
        let mut r = Packet {
            hops: -1,
            ..Packet::default()
        };
        let h = match meshcore::parse_header(p) {
            Ok(h) => h,
            Err(e) => {
                r.note = String::from_utf8_lossy(e).into_owned();
                return r;
            }
        };
        r.ok = true;
        r.kind = st(&h.type_name);
        r.hops = h.hcnt as i32;
        let path = st(&h.path);
        if !path.is_empty() {
            r.field("path", &path);
        }
        r.field(
            "route",
            ["flood+transport", "flood", "direct", "direct+transport"][h.route as usize & 3],
        );
        let (po, pa, m) = (h.path_off as usize, h.pay_off as usize, h.m as usize);
        let plen = h.hcnt as usize * h.hsz as usize;
        if po + plen > p.len() || pa + m > p.len() {
            r.ok = false;
            return r;
        }
        let pay = &p[pa..pa + m];
        let mut sig_ok = false;
        if h.kind == 4 && m > 100 {
            // ADVERT: the signature covers public key, time and the app data (at most 32 bytes)
            let al = (m - 100).min(32);
            let mut msg = pay[..36].to_vec();
            msg.extend_from_slice(&pay[100..100 + al]);
            sig_ok = crypto::ed25519_verify(&pay[..32], &msg, &pay[36..100]);
        }
        let o = meshcore::decode(&h, &p[po..po + plen], pay, sig_ok);
        if o.from.len != 0 {
            r.from = st(&o.from);
        }
        if o.to.len != 0 {
            r.to = st(&o.to);
        }
        r.decrypted = o.decrypted != 0;
        r.note = st(&o.note);
        r.detail = st(&o.detail);
        if o.has_node != 0 {
            let u = NodeUpdate::from_abi(r.from.clone(), &o.node);
            if let Some((la, lo, _)) = u.pos {
                r.position = Some((la, lo));
            }
            r.nodes.push(u);
        }
        if o.need_crypto != 0 {
            let via = h.via.as_bytes().to_vec();
            let kind = if h.kind == 5 || h.kind == 6 {
                h.kind
            } else {
                5
            };
            if !self.meshcore_group(kind, h.hcnt, &via, pay, &mut r) && h.kind != 5 && h.kind != 6 {
                r.note = "encrypted (direct)".into();
                r.detail = format!(
                    "to {} from {}{}",
                    r.to,
                    r.from,
                    String::from_utf8_lossy(&via)
                );
            }
        }
        r
    }

    /// GRP_TXT / GRP_DATA: the channel whose hash matches the first byte and whose MAC fits decrypts it.
    pub(super) fn meshcore_group(
        &self,
        kind: u8,
        hcnt: u8,
        via: &[u8],
        pay: &[u8],
        r: &mut Packet,
    ) -> bool {
        if pay.len() < 4 {
            return false;
        }
        let hash = pay[0];
        r.channel = format!("0x{hash:02x}");
        let mut any = false;
        for c in self.mc.iter().filter(|c| c.hash == hash) {
            any = true;
            let src = &pay[1..];
            let enc = &src[2..];
            if enc.is_empty() || !enc.len().is_multiple_of(16) {
                continue;
            }
            let mac = crypto::hmac_sha256(&c.secret, enc);
            if mac[..2] != src[..2] {
                continue;
            }
            let mut k16 = [0u8; 16];
            k16.copy_from_slice(&c.secret[..16]);
            let d = crypto::aes128_ecb_decrypt(&k16, enc);
            let g = meshcore::group_plain(kind, hcnt, via, &d);
            r.decrypted = true;
            r.channel = c.name.clone();
            r.kind = st(&g.type_name);
            r.note = st(&g.note);
            r.detail = st(&g.detail);
            if g.has_message != 0 {
                let t = TextMsg::from_abi(&c.name, &g.message);
                r.from = t.from.clone();
                r.to = c.name.clone();
                r.messages.push(t);
            }
            return true;
        }
        r.note = st(&meshcore::group_fail_note(hash, any));
        false
    }
}
