// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The start of an ELF shared library for `machine`.
fn elf(machine: u16, extra: &[u8]) -> Vec<u8> {
    let mut b = vec![0u8; 64];
    b[..4].copy_from_slice(b"\x7fELF");
    (b[4], b[5]) = (2, 1);
    b[16..18].copy_from_slice(&3u16.to_le_bytes());
    b[18..20].copy_from_slice(&machine.to_le_bytes());
    b.extend_from_slice(extra);
    b
}

/// The fields that the local header and the directory entry share.
fn fields(o: &mut Vec<u8>, deflate: bool, packed: usize, size: usize, name: &str) {
    o.extend_from_slice(&[20, 0, 0, 0]);
    o.extend_from_slice(&(if deflate { 8u16 } else { 0 }).to_le_bytes());
    o.extend_from_slice(&[0; 8]);
    o.extend_from_slice(&(packed as u32).to_le_bytes());
    o.extend_from_slice(&(size as u32).to_le_bytes());
    o.extend_from_slice(&(name.len() as u16).to_le_bytes());
    o.extend_from_slice(&[0, 0]);
}

/// A zip of `files`: (name, bytes, deflate).
fn zip(files: &[(&str, &[u8], bool)]) -> Vec<u8> {
    let (mut out, mut dir) = (Vec::new(), Vec::new());
    for &(name, bytes, deflate) in files {
        let data = if deflate { miniz_oxide::deflate::compress_to_vec(bytes, 6) } else { bytes.to_vec() };
        let offset = out.len() as u32;
        out.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        fields(&mut out, deflate, data.len(), bytes.len(), name);
        out.extend_from_slice(name.as_bytes());
        out.extend_from_slice(&data);
        dir.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
        dir.extend_from_slice(&[20, 0]);
        fields(&mut dir, deflate, data.len(), bytes.len(), name);
        dir.extend_from_slice(&[0; 10]);
        dir.extend_from_slice(&offset.to_le_bytes());
        dir.extend_from_slice(name.as_bytes());
    }
    let (dir_at, n) = (out.len() as u32, files.len() as u16);
    out.extend_from_slice(&dir);
    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    out.extend_from_slice(&[0; 4]);
    out.extend_from_slice(&n.to_le_bytes());
    out.extend_from_slice(&n.to_le_bytes());
    out.extend_from_slice(&(dir.len() as u32).to_le_bytes());
    out.extend_from_slice(&dir_at.to_le_bytes());
    out.extend_from_slice(&[0, 0]);
    out
}

#[test]
fn only_android_arm64_plugins_pass() {
    let good = elf(EM_AARCH64, b"libc.so\0libm.so\0");
    assert_eq!(check("rusty-air-sdr-codec-ambe2.so", &good), Ok(()));
    // a codec set of OnAir SDR is used as it is
    assert_eq!(check("onair-codec-tetrapol.so", &good), Ok(()));
    assert_eq!(stored_name("onair-codec-tetrapol.so").as_deref(), Some("onair-codec-tetrapol.so"));
    assert_eq!(check("libmbe-neo.so.2", &good), Ok(()));
    assert_eq!(stored_name("libmbe-neo.so.2").as_deref(), Some("libmbe-neo.so"));
    assert_eq!(stored_name("libmbe.so").as_deref(), Some("libmbe.so"));
    assert_eq!(stored_name("libmbe.so.bak"), None);
    assert!(check("libfoo.so", &good).unwrap_err().contains("rusty-air-sdr-codec-<id>.so"));
    assert!(check("rusty-air-sdr-codec-.so", &good).is_err());
    assert!(check("rusty-air-sdr-codec-ambe2.so", &elf(62, b"")).unwrap_err().contains("arm64-v8a"));
    assert!(check("rusty-air-sdr-codec-ambe2.so", &elf(EM_AARCH64, b"\0libc.so.6\0")).unwrap_err().contains("desktop Linux"));
    assert!(check("rusty-air-sdr-codec-ambe2.so", b"hello").unwrap_err().contains("not a shared library"));
}

#[test]
fn a_zip_gives_its_libraries_without_folders() {
    let lib = elf(EM_AARCH64, &[7u8; 3000]);
    let z = zip(&[("README.txt", b"text", false), ("arm64-v8a/rusty-air-sdr-codec-imbe.so", &lib, true), ("../../rusty-air-sdr-codec-ysf.so", &lib, false)]);
    let libs = zip_libraries(&z).unwrap();
    assert_eq!(libs.iter().map(|l| l.0.as_str()).collect::<Vec<_>>(), ["rusty-air-sdr-codec-imbe.so", "rusty-air-sdr-codec-ysf.so"]);
    assert!(libs.iter().all(|l| l.1 == lib));
    assert!(zip_libraries(b"not a zip, not a zip, not a zip").is_err());
    // a codec set has many files that are not libraries (licences, source)
    let many: Vec<(String, &[u8], bool)> = (0..200).map(|i| (format!("source/file{i}.c"), &b"int x;"[..], false)).collect();
    let mut files: Vec<(&str, &[u8], bool)> = many.iter().map(|f| (f.0.as_str(), f.1, f.2)).collect();
    files.push(("libmp3lame.so", &lib, true));
    assert_eq!(zip_libraries(&zip(&files)).unwrap().len(), 1);
    assert!(zip_libraries(&z[..z.len() - 30]).is_err());
}

#[test]
fn import_copies_good_files_once() {
    let dir = std::env::temp_dir().join(format!("rustyairsdr-codec-import-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let (from, to) = (dir.join("in"), dir.join("codecs"));
    std::fs::create_dir_all(&from).unwrap();
    let lib = elf(EM_AARCH64, b"android");
    std::fs::write(from.join("codecs.zip"), zip(&[("rusty-air-sdr-codec-ambe2.so", &lib, true), ("libfoo.so", &lib, true), ("libfaad.so", &lib, true), ("lib/arm64-v8a/libmbe-neo.so.2", &lib, true)])).unwrap();
    std::fs::write(from.join("rusty-air-sdr-codec-tetra.so"), elf(3, b"")).unwrap();
    std::fs::write(from.join("empty.zip"), zip(&[("a.txt", b"a", false)])).unwrap();
    let r = import_dir(&from, &to);
    assert_eq!(r.installed, ["rusty-air-sdr-codec-ambe2.so", "libmbe-neo.so.2"]);
    assert_eq!(r.refused.iter().map(|x| x.0.as_str()).collect::<Vec<_>>(), ["libfoo.so", "empty.zip", "rusty-air-sdr-codec-tetra.so"]);
    assert_eq!(r.not_used, ["libfaad.so"]);
    assert_eq!(std::fs::read(to.join("libmbe-neo.so")).unwrap(), lib);
    assert_eq!(std::fs::read(to.join("rusty-air-sdr-codec-ambe2.so")).unwrap(), lib);
    assert!(std::fs::metadata(to.join("rusty-air-sdr-codec-ambe2.so")).unwrap().permissions().readonly());
    assert!(!to.join("libfaad.so").exists() && !to.join("rusty-air-sdr-codec-tetra.so").exists());
    let text = r.text().unwrap();
    assert!(text.starts_with("Codecs installed: rusty-air-sdr-codec-ambe2.so, libmbe-neo.so.2.") && text.contains("Refused libfoo.so") && text.ends_with("Not used by RustyAirSDR: libfaad.so."));
    // the second start does not copy the same file again, and a new build replaces the old one
    assert!(import_dir(&from, &to).installed.is_empty());
    std::fs::write(from.join("rusty-air-sdr-codec-ambe2.so"), elf(EM_AARCH64, b"newer")).unwrap();
    assert_eq!(import_dir(&from, &to).installed, ["rusty-air-sdr-codec-ambe2.so"]);
    assert_eq!(Report::default().text(), None);
    // one picked file of another kind is refused with a reason
    std::fs::write(from.join("notes.txt"), b"text").unwrap();
    let mut one = Report::default();
    import_file(&from.join("notes.txt"), &to, &mut one);
    assert_eq!(one.refused.len(), 1);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The import of a real codec set: `CODEC_ZIP=<file> cargo test -p rusty-air-sdr-app --lib real_zip -- --ignored --nocapture`.
#[test]
#[ignore = "needs a codec zip of the user"]
fn real_zip() {
    let path = std::env::var_os("CODEC_ZIP").expect("set CODEC_ZIP");
    let to = std::env::temp_dir().join(format!("rustyairsdr-real-zip-{}", std::process::id()));
    let mut r = Report::default();
    import_file(std::path::Path::new(&path), &to, &mut r);
    println!("{}", r.text().unwrap_or_default());
    let _ = std::fs::remove_dir_all(&to);
}
