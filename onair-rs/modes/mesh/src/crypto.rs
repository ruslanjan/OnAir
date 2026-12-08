// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ciphers of the mesh protocols, on the RustCrypto crates: AES-CTR (Meshtastic channels: 128 bit big-endian counter, nonce =
//! packet id as 64 bit little endian + sender + zero counter; firmware CryptoEngine.cpp), AES-128-ECB and HMAC-SHA256 (MeshCore
//! Utils::encryptThenMAC / MACThenDecrypt), SHA-256 (MeshCore channel hashes) and Ed25519 (MeshCore advert signatures).

use aes::cipher::{BlockCipherDecrypt, BlockCipherEncrypt, KeyInit, KeyIvInit, StreamCipher};
use hmac::{Hmac, Mac};
use sha2::{Digest, Sha256};

/// AES-CTR in place with a 16 or 32 byte key; false for another key length.
pub fn aes_ctr(key: &[u8], nonce: &[u8; 16], data: &mut [u8]) -> bool {
    match key.len() {
        16 => match ctr::Ctr128BE::<aes::Aes128>::new_from_slices(key, nonce) {
            Ok(mut c) => {
                c.apply_keystream(data);
                true
            }
            Err(_) => false,
        },
        32 => match ctr::Ctr128BE::<aes::Aes256>::new_from_slices(key, nonce) {
            Ok(mut c) => {
                c.apply_keystream(data);
                true
            }
            Err(_) => false,
        },
        _ => false,
    }
}

/// The Meshtastic nonce of a packet.
pub fn meshtastic_nonce(packet_id: u32, from: u32) -> [u8; 16] {
    let mut n = [0u8; 16];
    n[..4].copy_from_slice(&packet_id.to_le_bytes());
    n[8..12].copy_from_slice(&from.to_le_bytes());
    n
}

/// AES-128-ECB, zero padded to whole blocks.
pub fn aes128_ecb_encrypt(key: &[u8; 16], data: &[u8]) -> Vec<u8> {
    let c = aes::Aes128::new(key.into());
    let mut out = data.to_vec();
    out.resize(data.len().div_ceil(16) * 16, 0);
    for ch in out.chunks_mut(16) {
        let mut b = aes::Block::default();
        b.copy_from_slice(ch);
        c.encrypt_block(&mut b);
        ch.copy_from_slice(&b);
    }
    out
}

/// AES-128-ECB decryption of the whole blocks of `data`.
pub fn aes128_ecb_decrypt(key: &[u8; 16], data: &[u8]) -> Vec<u8> {
    let c = aes::Aes128::new(key.into());
    let mut out = data[..data.len() / 16 * 16].to_vec();
    for ch in out.chunks_mut(16) {
        let mut b = aes::Block::default();
        b.copy_from_slice(ch);
        c.decrypt_block(&mut b);
        ch.copy_from_slice(&b);
    }
    out
}

pub fn sha256(data: &[u8]) -> [u8; 32] {
    let h = Sha256::digest(data);
    let mut o = [0u8; 32];
    o.copy_from_slice(&h);
    o
}

pub fn hmac_sha256(key: &[u8], data: &[u8]) -> [u8; 32] {
    let mut o = [0u8; 32];
    if let Ok(mut m) = <Hmac<Sha256> as KeyInit>::new_from_slice(key) {
        m.update(data);
        o.copy_from_slice(&m.finalize().into_bytes());
    }
    o
}

/// Ed25519 public key of a 32 byte seed.
pub fn ed25519_public(seed: &[u8; 32]) -> [u8; 32] {
    ed25519_dalek::SigningKey::from_bytes(seed)
        .verifying_key()
        .to_bytes()
}

pub fn ed25519_sign(seed: &[u8; 32], msg: &[u8]) -> [u8; 64] {
    use ed25519_dalek::Signer;
    ed25519_dalek::SigningKey::from_bytes(seed)
        .sign(msg)
        .to_bytes()
}

pub fn ed25519_verify(public: &[u8], msg: &[u8], sig: &[u8]) -> bool {
    use ed25519_dalek::Verifier;
    let (Ok(p), Ok(s)) = (<[u8; 32]>::try_from(public), <[u8; 64]>::try_from(sig)) else {
        return false;
    };
    let Ok(k) = ed25519_dalek::VerifyingKey::from_bytes(&p) else {
        return false;
    };
    k.verify(msg, &ed25519_dalek::Signature::from_bytes(&s))
        .is_ok()
}

/// Base64 (standard or URL alphabet, padding optional) to bytes; None when it is not base64.
pub fn base64_decode(s: &str) -> Option<Vec<u8>> {
    let mut out = Vec::new();
    let (mut acc, mut bits) = (0u32, 0);
    let mut any = false;
    for c in s.bytes() {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' | b'-' => 62,
            b'/' | b'_' => 63,
            b'=' => break,
            b' ' | b'\n' | b'\r' | b'\t' => continue,
            _ => return None,
        };
        any = true;
        acc = (acc << 6) | v as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
        }
    }
    any.then_some(out)
}

/// Hex (spaces and colons ignored) to bytes.
pub fn hex_decode(s: &str) -> Option<Vec<u8>> {
    let t: Vec<u8> = s.bytes().filter(|c| *c != b' ' && *c != b':').collect();
    if t.is_empty() || !t.len().is_multiple_of(2) || !t.iter().all(|c| c.is_ascii_hexdigit()) {
        return None;
    }
    let d = |c: u8| (c as char).to_digit(16).unwrap_or(0) as u8;
    Some(t.chunks(2).map(|p| d(p[0]) << 4 | d(p[1])).collect())
}

pub fn hex(p: &[u8]) -> String {
    p.iter().map(|b| format!("{b:02x}")).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_answers() {
        // FIPS 180-2 "abc"
        assert_eq!(
            hex(&sha256(b"abc")),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        // RFC 4231 case 2
        assert_eq!(
            hex(&hmac_sha256(b"Jefe", b"what do ya want for nothing?")),
            "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"
        );
        // FIPS 197 C.1
        let k: [u8; 16] = core::array::from_fn(|i| i as u8);
        let pt = hex_decode("00112233445566778899aabbccddeeff").unwrap();
        assert_eq!(
            hex(&aes128_ecb_encrypt(&k, &pt)),
            "69c4e0d86a7b0430d8cdb78070b4c55a"
        );
        assert_eq!(aes128_ecb_decrypt(&k, &aes128_ecb_encrypt(&k, &pt)), pt);
        // RFC 8032 test 1
        let seed: [u8; 32] =
            hex_decode("9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60")
                .unwrap()
                .try_into()
                .unwrap();
        assert_eq!(
            hex(&ed25519_public(&seed)),
            "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a"
        );
        let sig = ed25519_sign(&seed, b"");
        assert!(ed25519_verify(&ed25519_public(&seed), b"", &sig));
        assert!(!ed25519_verify(&ed25519_public(&seed), b"x", &sig));
        assert_eq!(base64_decode("izOH6cXN6mrJ5e26oRXNcg==").unwrap()[0], 0x8b);
        let mut d = *b"hello world, this is longer than a block";
        let n = meshtastic_nonce(1, 2);
        assert!(aes_ctr(&k, &n, &mut d));
        assert!(aes_ctr(&k, &n, &mut d));
        assert_eq!(&d, b"hello world, this is longer than a block");
    }
}
