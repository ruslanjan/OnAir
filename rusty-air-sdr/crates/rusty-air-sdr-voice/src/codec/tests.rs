// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Codec table, registry and codec program tests.

use super::*;

struct Fake;
impl SpeechCodec for Fake {
    fn sample_rate(&self) -> u32 {
        8000
    }
    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        vec![i16::from(coded.first().copied().unwrap_or(0)); 160]
    }
}

#[test]
fn table() {
    assert_eq!(find_codec("ambe2").unwrap().kind, CodecKind::Patented);
    assert!(find_codec("").is_none() && find_codec("x").is_none());
    assert_eq!(frame_bytes("imbe"), 23);
    assert_eq!(frame_bytes("x"), 0);
    // 72 bits of AMBE code words give 9 bytes, MSB first
    let mut bits = vec![0u8; 72];
    bits[0] = 1;
    bits[71] = 1;
    let p = pack_code_words(&bits);
    assert_eq!((p.len(), p[0], p[8]), (9, 0x80, 0x01));
}

#[test]
fn registry() {
    let r = CodecRegistry::new();
    assert!(r.decoder("ambe2").is_none());
    r.set(
        "ambe2",
        Some(Arc::new(|| Some(Box::new(Fake) as Box<dyn SpeechCodec>))),
        "test",
    );
    let mut d = r.decoder("ambe2").unwrap();
    assert_eq!(d.decode(&[7]).len(), 160);
    assert!(
        r.status_line(find_codec("ambe2").unwrap(), Path::new("/x"))
            .contains("test")
    );
    r.set("ambe2", None, "");
    assert!(
        r.status_line(find_codec("ambe2").unwrap(), Path::new("/x"))
            .contains("rusty-air-sdr-codec-ambe2")
    );
    let st = r.register_programs(&[PathBuf::from("/nonexistent")], &|_| true);
    assert!(st.iter().all(|(_, s)| *s == CodecStatus::NotInstalled));
}

#[cfg(unix)]
#[test]
fn a_codec_program() {
    // A shell codec: says 8000 Hz, then answers every frame with 2 samples of 0x0101.
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-codec-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join(codec_program_name("ambe2"));
    std::fs::write(
        &p,
        "#!/bin/sh\nprintf '\\100\\037\\000\\000'\nwhile dd bs=1 count=14 status=none of=/dev/null; do printf '\\002\\000\\001\\001\\001\\001'; done\n",
    )
    .unwrap();
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o755)).unwrap();
    let r = CodecRegistry::new();
    let st = r.register_programs(std::slice::from_ref(&dir), &|id| id == "ambe2");
    assert!(st.contains(&("ambe2".into(), CodecStatus::Ready)), "{st:?}");
    assert!(st.contains(&("imbe".into(), CodecStatus::NotInstalled)));
    let mut d = r.decoder("ambe2").unwrap();
    assert_eq!(d.sample_rate(), 8000);
    assert_eq!(d.decode(&[0; 12]), vec![0x0101, 0x0101]);
    let st = r.register_programs(std::slice::from_ref(&dir), &|_| false);
    assert!(st.contains(&("ambe2".into(), CodecStatus::NoticeRequired)));
    std::fs::remove_dir_all(dir).ok();
}

/// B10: the rows without a plug-in id show their note, not an empty
/// program name; the count says how many decoders are ready.
#[test]
fn rows_without_id_and_the_count() {
    let r = CodecRegistry::new();
    for c in CODECS.iter().filter(|c| c.id.is_empty()) {
        let l = r.status_line(c, Path::new("/x"));
        assert_eq!(l, c.note);
        assert!(!l.contains("rusty-air-sdr-codec-"));
    }
    let st = r.register_programs(&[PathBuf::from("/nonexistent")], &|_| true);
    assert_eq!(st.len(), 8);
    assert_eq!(scan_summary(&st), "0 of 8 codec decoders found");
    let mut st = st;
    st[0].1 = CodecStatus::Ready;
    st[1].1 = CodecStatus::NoticeRequired;
    assert_eq!(
        scan_summary(&st),
        "1 of 8 codec decoders found; 1 wait for the notice to be accepted"
    );
}
