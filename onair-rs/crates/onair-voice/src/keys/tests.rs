// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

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
