// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[allow(clippy::too_many_arguments)]
fn file1(
    id: &str,
    title: &str,
    cat: &str,
    src: &str,
    lic: &str,
    attr: &str,
    est: u64,
    url: &str,
    rel: &str,
    root: Root,
) -> Pack {
    Pack {
        id: id.into(),
        title: title.into(),
        category: cat.into(),
        source: src.into(),
        licence: lic.into(),
        attribution: attr.into(),
        est_bytes: est,
        root,
        files: vec![PackFile {
            url: url.into(),
            rel: rel.into(),
            ..Default::default()
        }],
    }
}

/// The built-in catalog (the C++ list without the map tile packs).
pub fn builtin_catalog() -> Vec<Pack> {
    let mut v = Vec::new();
    let (ck, ck_l, ck_a) = (
        "CelesTrak (celestrak.org)",
        "Public data, free use with credit",
        "T.S. Kelso, CelesTrak",
    );
    for (id, name, group, file, est) in [
        (
            "tle-weather",
            "Weather satellites",
            "weather",
            "weather.txt",
            20u64 << 10,
        ),
        (
            "tle-stations",
            "Space stations",
            "stations",
            "stations.txt",
            6 << 10,
        ),
        ("tle-orbcomm", "Orbcomm", "orbcomm", "orbcomm.txt", 8 << 10),
        (
            "tle-amateur",
            "Amateur radio satellites",
            "amateur",
            "amateur.txt",
            30 << 10,
        ),
        (
            "tle-globalstar",
            "Globalstar",
            "globalstar",
            "globalstar.txt",
            8 << 10,
        ),
    ] {
        v.push(file1(
            id,
            &format!("Satellite elements: {name}"),
            "Satellites",
            ck,
            ck_l,
            ck_a,
            est,
            &format!("https://celestrak.org/NORAD/elements/gp.php?GROUP={group}&FORMAT=tle"),
            &format!("tle/{file}"),
            Root::Data,
        ));
    }
    v.push(Pack {
        id: "airports".into(),
        title: "Airports and their frequencies".into(),
        category: "Airports".into(),
        source: "OurAirports (davidmegginson.github.io/ourairports-data)".into(),
        licence: "Public domain".into(),
        attribution: "David Megginson and contributors, OurAirports".into(),
        est_bytes: 14 << 20,
        root: Root::Data,
        files: vec![
            PackFile {
                url: "https://davidmegginson.github.io/ourairports-data/airports.csv".into(),
                rel: "packs/airports/airports.csv".into(),
                ..Default::default()
            },
            PackFile {
                url: "https://davidmegginson.github.io/ourairports-data/airport-frequencies.csv"
                    .into(),
                rel: "packs/airports/airport-frequencies.csv".into(),
                ..Default::default()
            },
        ],
    });
    for cc in ["DE", "GB", "FR", "PL", "NL", "LT", "AT", "CH"] {
        v.push(file1(
            &format!("dab-tii-{}", cc.to_lowercase()),
            &format!("DAB transmitter list (TII): {cc}"),
            "Transmitters",
            "OnAir-channels (github.com/ruslanjan/OnAir-channels, a fork of adswill/OnAir-channels)",
            "CC0 (public domain)",
            "OnAir-channels contributors",
            40 << 10,
            &format!(
                "https://raw.githubusercontent.com/ruslanjan/OnAir-channels/main/dab-tii/{cc}.csv"
            ),
            &format!("dab-tii-{cc}.csv"),
            Root::Cache,
        ));
    }
    v
}

pub(super) fn safe_rel(rel: &str) -> bool {
    crate::backup::safe_rel_path(rel, 240)
}

/// Extra packs from the user: tab separated, one file per line:
/// `id title category source licence attribution url rel [bytes [sha256]]`;
/// lines with the same id are files of one pack; `#` comments. Bad lines
/// are listed in the second item.
pub fn parse_catalog_tsv(text: &str) -> (Vec<Pack>, Vec<String>) {
    let mut v: Vec<Pack> = Vec::new();
    let mut errs = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.trim_end_matches('\r');
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let c: Vec<&str> = line.split('\t').collect();
        if c.len() < 8 {
            errs.push(format!(
                "line {}: needs 8 or more tab separated fields",
                n + 1
            ));
            continue;
        }
        if !safe_rel(c[7]) {
            errs.push(format!(
                "line {}: the path must stay inside the data folder",
                n + 1
            ));
            continue;
        }
        if !c[6].starts_with("https://") && !c[6].starts_with("file://") {
            errs.push(format!("line {}: the address must be https", n + 1));
            continue;
        }
        let f = PackFile {
            url: c[6].into(),
            rel: c[7].into(),
            bytes: c.get(8).and_then(|s| s.trim().parse().ok()).unwrap_or(0),
            sha256: c
                .get(9)
                .map(|s| s.trim().to_lowercase())
                .unwrap_or_default(),
        };
        let i = match v.iter().position(|p| p.id == c[0]) {
            Some(i) => i,
            None => {
                v.push(Pack {
                    id: c[0].into(),
                    title: c[1].into(),
                    category: c[2].into(),
                    source: c[3].into(),
                    licence: c[4].into(),
                    attribution: c[5].into(),
                    ..Default::default()
                });
                v.len() - 1
            }
        };
        v[i].est_bytes += f.bytes;
        v[i].files.push(f);
    }
    (v, errs)
}

impl Fetcher for FileFetcher {
    fn fetch(
        &self,
        url: &str,
        out: &Path,
        max_bytes: u64,
        cancel: &AtomicBool,
        tick: &dyn Fn(u64),
    ) -> Result<(), FetchError> {
        let path = url
            .strip_prefix("file://")
            .ok_or_else(|| FetchError::Refused(format!("only file:// addresses: {url}")))?;
        let mut src = std::fs::File::open(path).map_err(|e| FetchError::Refused(e.to_string()))?;
        let mut dst = std::fs::File::create(out).map_err(|e| FetchError::Failed(e.to_string()))?;
        let mut buf = vec![0u8; 1 << 16];
        let mut n: u64 = 0;
        loop {
            if cancel.load(Ordering::Relaxed) {
                return Err(FetchError::Cancelled);
            }
            let k = src
                .read(&mut buf)
                .map_err(|e| FetchError::Failed(e.to_string()))?;
            if k == 0 {
                return Ok(());
            }
            n += k as u64;
            if n > max_bytes {
                return Err(FetchError::Failed(
                    "the file is larger than expected".into(),
                ));
            }
            std::io::Write::write_all(&mut dst, &buf[..k])
                .map_err(|e| FetchError::Failed(e.to_string()))?;
            tick(n);
        }
    }
}

/// The SHA-256 of a file, hex (None when it cannot be read).
pub fn sha256_file(p: &Path) -> Option<String> {
    let mut f = std::fs::File::open(p).ok()?;
    let mut h = Sha256::new();
    let mut buf = vec![0u8; 1 << 16];
    loop {
        let k = f.read(&mut buf).ok()?;
        if k == 0 {
            break;
        }
        h.update(&buf[..k]);
    }
    Some(h.finalize().iter().map(|b| format!("{b:02x}")).collect())
}
