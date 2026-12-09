// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Backup and restore of the user's data. Port of core/src/backup/backup.cpp
//! (without the encrypted secrets, see the README).
//!
//! The archive (`.onairbackup`) is an ordinary zip whose entries are stored
//! (not compressed), so any zip tool opens it:
//! * `manifest.txt`: the format, the app version, the items and the files;
//! * `data/<path>`: files from the data folder.
//!
//! The reader refuses compressed or encrypted entries (a zip bomb needs
//! compression), zip64, duplicate or unsafe names, sizes over the limits, a
//! bad CRC, and overlapping or out-of-range offsets. A restore writes only
//! the files of the manifest, only inside the data folder, never code
//! (libraries, scripts, executables, the plugin folders), each file
//! atomically.

use crate::util;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

pub const FORMAT: i32 = 1;
pub const EXT: &str = ".onairbackup";
pub const MANIFEST: &str = "manifest.txt";

/// One thing the user can tick.
#[derive(Debug, Clone, Copy)]
pub struct ItemDef {
    pub id: &'static str,
    pub label: &'static str,
    /// Paths relative to the data folder: "dir/" is the whole folder,
    /// "*.ext" the files of the data folder itself with that extension.
    pub paths: &'static [&'static str],
}

/// What can be backed up (the files of this crate's data folder).
pub const CATALOG: [ItemDef; 5] = [
    ItemDef {
        id: "memories",
        label: "Memories and frequency lists",
        paths: &["memories.json", "memory-lists.json", "frequencies.json"],
    },
    ItemDef {
        id: "presets",
        label: "Presets",
        paths: &["presets.json", "*.onairpreset", "presets/"],
    },
    ItemDef {
        id: "bandplans",
        label: "Your band plans",
        paths: &["bandplans/"],
    },
    ItemDef {
        id: "history",
        label: "Decode history and sessions",
        paths: &["history/", "sessions.jsonl"],
    },
    ItemDef {
        id: "packs",
        label: "Data pack records (not the pack files)",
        paths: &["packs/"],
    },
];

pub fn find_item(id: &str) -> Option<&'static ItemDef> {
    CATALOG.iter().find(|d| d.id == id)
}

/// The item a data-folder file belongs to (None: nobody asked to keep it).
pub fn item_of_path(rel: &str) -> Option<&'static str> {
    CATALOG
        .iter()
        .find(|d| {
            d.paths.iter().any(|p| {
                if let Some(ext) = p.strip_prefix('*') {
                    !rel.contains('/') && rel.len() > ext.len() && rel.ends_with(ext)
                } else if p.ends_with('/') {
                    rel.len() > p.len() && rel.starts_with(p)
                } else {
                    rel == *p
                }
            })
        })
        .map(|d| d.id)
}

/// A name that stays inside the target folder.
pub fn safe_rel_path(rel: &str, max_len: usize) -> bool {
    if rel.is_empty() || rel.len() > max_len || rel.starts_with(['/', '\\']) {
        return false;
    }
    rel.split('/').all(|part| {
        !part.is_empty()
            && part != "."
            && part != ".."
            && !part.ends_with(['.', ' '])
            && !part
                .chars()
                .any(|c| (c as u32) < 32 || c as u32 == 127 || c == '\\' || c == ':')
    })
}

/// False for a path a backup may never write (code, or a temporary name).
pub fn restorable_path(rel: &str) -> bool {
    if !safe_rel_path(rel, 240) {
        return false;
    }
    let l = rel.to_lowercase();
    let first = l.split('/').next().unwrap_or("");
    if ["codecs", "plugins", "plugin", "bin", "lib", "libs", "sdk"].contains(&first)
        || l.contains(".onairtmp")
    {
        return false;
    }
    const EXTS: [&str; 27] = [
        ".dylib",
        ".so",
        ".dll",
        ".exe",
        ".bat",
        ".cmd",
        ".com",
        ".msi",
        ".sh",
        ".command",
        ".app",
        ".jar",
        ".apk",
        ".scr",
        ".ps1",
        ".vbs",
        ".js",
        ".py",
        ".pl",
        ".rb",
        ".lnk",
        ".desktop",
        ".jnilib",
        ".node",
        ".bundle",
        ".framework",
        ".plugin",
    ];
    let name = l.rsplit('/').next().unwrap_or("");
    if let Some(dot) = name.rfind('.')
        && EXTS.contains(&&name[dot..])
    {
        return false;
    }
    !l.contains(".so.")
}

/// One file of an archive.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub name: String,
    pub data: Vec<u8>,
}

/// Limits of the reader.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    pub max_entries: usize,
    pub max_entry_bytes: u64,
    pub max_total_bytes: u64,
    pub max_name_len: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            max_entries: 20_000,
            max_entry_bytes: 512 << 20,
            max_total_bytes: 2048 << 20,
            max_name_len: 240,
        }
    }
}

fn put16(o: &mut Vec<u8>, v: u16) {
    o.extend_from_slice(&v.to_le_bytes());
}
fn put32(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&v.to_le_bytes());
}
fn g16(b: &[u8], p: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(p..p + 2)?.try_into().ok()?))
}
fn g32(b: &[u8], p: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(p..p + 4)?.try_into().ok()?))
}

/// A zip with stored entries (1980-01-01 00:00 as the time of every
/// entry, so the same entries give the same bytes).
pub fn zip_pack(entries: &[Entry]) -> Vec<u8> {
    let mut o = Vec::new();
    let mut central = Vec::new();
    for e in entries {
        let crc = crc32fast::hash(&e.data);
        let off = o.len() as u32;
        let size = e.data.len() as u32;
        let name = e.name.as_bytes();
        // local header
        put32(&mut o, 0x0403_4b50);
        put16(&mut o, 20);
        put16(&mut o, 0x0800); // UTF-8 names
        put16(&mut o, 0);
        put16(&mut o, 0);
        put16(&mut o, 0x21); // 1980-01-01
        put32(&mut o, crc);
        put32(&mut o, size);
        put32(&mut o, size);
        put16(&mut o, name.len() as u16);
        put16(&mut o, 0);
        o.extend_from_slice(name);
        o.extend_from_slice(&e.data);
        // central directory entry
        put32(&mut central, 0x0201_4b50);
        put16(&mut central, 20);
        put16(&mut central, 20);
        put16(&mut central, 0x0800);
        put16(&mut central, 0);
        put16(&mut central, 0);
        put16(&mut central, 0x21);
        put32(&mut central, crc);
        put32(&mut central, size);
        put32(&mut central, size);
        put16(&mut central, name.len() as u16);
        put16(&mut central, 0);
        put16(&mut central, 0);
        put16(&mut central, 0);
        put16(&mut central, 0);
        put32(&mut central, 0);
        put32(&mut central, off);
        central.extend_from_slice(name);
    }
    let cd_off = o.len() as u32;
    let cd_len = central.len() as u32;
    o.extend_from_slice(&central);
    put32(&mut o, 0x0605_4b50);
    put16(&mut o, 0);
    put16(&mut o, 0);
    put16(&mut o, entries.len() as u16);
    put16(&mut o, entries.len() as u16);
    put32(&mut o, cd_len);
    put32(&mut o, cd_off);
    put16(&mut o, 0);
    o
}

/// Read a stored zip (see the module text for what is refused).
pub fn zip_unpack(z: &[u8], lim: &Limits) -> Result<Vec<Entry>, String> {
    if z.len() < 22 {
        return Err("not a backup file (too small)".into());
    }
    let lo = z.len().saturating_sub(22 + 65_535);
    let eocd = (lo..=z.len() - 22)
        .rev()
        .find(|&p| g32(z, p) == Some(0x0605_4b50))
        .ok_or("not a backup file (no zip directory)")?;
    let bad = |w: &str| Err(format!("damaged backup file: {w}"));
    let n = g16(z, eocd + 10).unwrap_or(0) as usize;
    let cd_len = g32(z, eocd + 12).unwrap_or(0) as usize;
    let cd_off = g32(z, eocd + 16).unwrap_or(0) as usize;
    if g16(z, eocd + 4) != Some(0) || g16(z, eocd + 8) != g16(z, eocd + 10) {
        return bad("multi-part archives are not supported");
    }
    if n == 0xFFFF || cd_off == 0xFFFF_FFFF {
        return bad("zip64 is not supported");
    }
    if n > lim.max_entries {
        return bad("too many entries");
    }
    if cd_off.checked_add(cd_len).is_none_or(|e| e > eocd) {
        return bad("the directory lies outside the file");
    }
    let mut out = Vec::with_capacity(n);
    let mut names = BTreeSet::new();
    let mut spans: Vec<(usize, usize)> = Vec::new();
    let mut total: u64 = 0;
    let mut p = cd_off;
    for _ in 0..n {
        if g32(z, p) != Some(0x0201_4b50) || p + 46 > cd_off + cd_len {
            return bad("a directory entry is broken");
        }
        let flags = g16(z, p + 8).unwrap_or(0);
        let method = g16(z, p + 10).unwrap_or(0);
        let crc = g32(z, p + 16).unwrap_or(0);
        let csize = g32(z, p + 20).unwrap_or(0);
        let usize_ = g32(z, p + 24).unwrap_or(0);
        let nlen = g16(z, p + 28).unwrap_or(0) as usize;
        let xlen = g16(z, p + 30).unwrap_or(0) as usize;
        let clen = g16(z, p + 32).unwrap_or(0) as usize;
        let loff = g32(z, p + 42).unwrap_or(0) as usize;
        let name_b = z
            .get(p + 46..p + 46 + nlen)
            .ok_or("damaged backup file: a name lies outside the file")?;
        p += 46 + nlen + xlen + clen;
        if p > cd_off + cd_len {
            return bad("a directory entry is broken");
        }
        let name = std::str::from_utf8(name_b)
            .map_err(|_| "damaged backup file: a name is not UTF-8")?
            .to_string();
        if flags & 1 != 0 {
            return Err(format!("{name}: encrypted entries are not supported"));
        }
        if method != 0 {
            return Err(format!(
                "{name}: compressed entries are not supported (this is not an OnAir backup)"
            ));
        }
        if csize == 0xFFFF_FFFF || usize_ == 0xFFFF_FFFF || loff == 0xFFFF_FFFF {
            return bad("zip64 is not supported");
        }
        if csize != usize_ {
            return Err(format!("{name}: the sizes do not agree"));
        }
        if !safe_rel_path(&name, lim.max_name_len) {
            return Err(format!("unsafe name in the backup: {name:?}"));
        }
        if !names.insert(name.clone()) {
            return Err(format!("the name {name} is in the backup twice"));
        }
        if csize as u64 > lim.max_entry_bytes {
            return Err(format!("{name} is larger than the limit"));
        }
        total += csize as u64;
        if total > lim.max_total_bytes {
            return bad("the files are larger than the limit");
        }
        if g32(z, loff) != Some(0x0403_4b50) {
            return bad("a file header is missing");
        }
        let lnlen = g16(z, loff + 26).unwrap_or(0) as usize;
        let lxlen = g16(z, loff + 28).unwrap_or(0) as usize;
        if z.get(loff + 30..loff + 30 + lnlen) != Some(name_b) {
            return bad("a file header does not match the directory");
        }
        let start = loff + 30 + lnlen + lxlen;
        let end = start + csize as usize;
        if end > cd_off {
            return bad("a file lies outside the data area");
        }
        spans.push((loff, end));
        let data = &z[start..end];
        if crc32fast::hash(data) != crc {
            return Err(format!(
                "{name}: the checksum is wrong (the file is damaged)"
            ));
        }
        out.push(Entry {
            name,
            data: data.to_vec(),
        });
    }
    spans.sort();
    if spans.windows(2).any(|w| w[1].0 < w[0].1) {
        return bad("files overlap");
    }
    Ok(out)
}

/// What is in a backup.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Manifest {
    pub format: i32,
    pub app: String,
    pub created: String,
    pub secrets: bool,
    /// (id, files, bytes)
    pub items: Vec<(String, u64, u64)>,
    /// (name, bytes, item)
    pub files: Vec<(String, u64, String)>,
}

pub fn write_manifest(m: &Manifest) -> String {
    let mut o = format!(
        "OnAir backup\nformat={}\napp={}\ncreated={}\nsecrets={}\n",
        m.format,
        m.app,
        m.created,
        u8::from(m.secrets)
    );
    for (id, f, b) in &m.items {
        o.push_str(&format!("item\t{id}\t{f}\t{b}\n"));
    }
    for (n, b, i) in &m.files {
        o.push_str(&format!("file\t{n}\t{b}\t{i}\n"));
    }
    o
}

pub fn parse_manifest(text: &str) -> Option<Manifest> {
    let mut lines = text.lines();
    if lines.next()?.trim_end_matches('\r') != "OnAir backup" {
        return None;
    }
    let mut m = Manifest::default();
    let num = |s: &str| -> Option<u64> {
        (!s.is_empty() && s.len() <= 18 && s.bytes().all(|b| b.is_ascii_digit()))
            .then(|| s.parse().ok())?
    };
    for line in lines {
        let line = line.trim_end_matches('\r');
        if let Some(v) = line.strip_prefix("format=") {
            m.format = num(v)? as i32;
        } else if let Some(v) = line.strip_prefix("app=") {
            m.app = v.into();
        } else if let Some(v) = line.strip_prefix("created=") {
            m.created = v.into();
        } else if let Some(v) = line.strip_prefix("secrets=") {
            m.secrets = v == "1";
        } else if line.starts_with("item\t") || line.starts_with("file\t") {
            let t: Vec<&str> = line.split('\t').collect();
            if t.len() != 4 {
                return None;
            }
            if t[0] == "item" {
                m.items.push((t[1].into(), num(t[2])?, num(t[3])?));
            } else {
                m.files.push((t[1].into(), num(t[2])?, t[3].into()));
            }
        }
    }
    (m.format > 0).then_some(m)
}

/// The entries must be exactly the manifest's files plus the manifest.
pub fn check_manifest(m: &Manifest, entries: &[Entry]) -> Result<(), String> {
    let mut want: BTreeMap<String, u64> = BTreeMap::new();
    for (n, b, item) in &m.files {
        if !restorable_path(n) {
            return Err(format!(
                "the backup lists a file that may not be restored: {n}"
            ));
        }
        if item_of_path(n) != Some(item.as_str()) {
            return Err(format!("the file {n} does not belong to the item {item}"));
        }
        want.insert(format!("data/{n}"), *b);
    }
    for e in entries {
        if e.name == MANIFEST {
            continue;
        }
        match want.remove(&e.name) {
            Some(b) if b == e.data.len() as u64 => {}
            Some(_) => {
                return Err(format!(
                    "{}: the size does not agree with the manifest",
                    e.name
                ));
            }
            None => return Err(format!("{} is not in the manifest", e.name)),
        }
    }
    match want.keys().next() {
        Some(n) => Err(format!("{n} is in the manifest but not in the backup")),
        None => Ok(()),
    }
}

/// Numeric parts compared: <0 a older, 0 equal, >0 a newer.
pub fn compare_versions(a: &str, b: &str) -> std::cmp::Ordering {
    let parts = |s: &str| -> Vec<u64> {
        let mut v = Vec::new();
        let (mut cur, mut any) = (0u64, false);
        for c in s.chars() {
            if let Some(d) = c.to_digit(10) {
                cur = (cur * 10 + d as u64).min(1_000_000);
                any = true;
            } else if any {
                v.push(cur);
                cur = 0;
                any = false;
                if c != '.' {
                    return v;
                }
            }
        }
        if any {
            v.push(cur);
        }
        v
    };
    let (x, y) = (parts(a), parts(b));
    for i in 0..x.len().max(y.len()) {
        let o = x.get(i).unwrap_or(&0).cmp(y.get(i).unwrap_or(&0));
        if o.is_ne() {
            return o;
        }
    }
    std::cmp::Ordering::Equal
}

/// Ok(None): fine. Ok(Some(warning)): from a newer app. Err: refused.
pub fn check_version(m: &Manifest, this_app: &str) -> Result<Option<String>, String> {
    if m.format > FORMAT {
        return Err(format!(
            "This backup was made by a newer OnAir (backup format {}); update OnAir to restore it.",
            m.format
        ));
    }
    if m.format < 1 {
        return Err("Not an OnAir backup.".into());
    }
    if !m.app.is_empty() && compare_versions(&m.app, this_app).is_gt() {
        return Ok(Some(format!(
            "This backup is from OnAir {}, newer than this {this_app}. Some data may not be understood.",
            m.app
        )));
    }
    Ok(None)
}

/// The files of the data folder (relative, '/' separated), recursively.
pub fn list_data(root: &Path) -> Vec<String> {
    fn walk(dir: &Path, prefix: &str, out: &mut Vec<String>, depth: u32) {
        if depth > 8 {
            return;
        }
        for e in std::fs::read_dir(dir).into_iter().flatten().flatten() {
            let Ok(name) = e.file_name().into_string() else {
                continue;
            };
            let rel = if prefix.is_empty() {
                name.clone()
            } else {
                format!("{prefix}/{name}")
            };
            let Ok(ft) = e.file_type() else { continue };
            if ft.is_dir() {
                walk(&e.path(), &rel, out, depth + 1);
            } else if ft.is_file() {
                out.push(rel);
            }
        }
    }
    let mut v = Vec::new();
    walk(root, "", &mut v, 0);
    v.sort();
    v
}

/// Make a backup of the ticked items of a data folder.
pub fn create(
    root: &Path,
    ids: &[&str],
    app: &str,
    now_ms: i64,
) -> Result<(Vec<u8>, Manifest), String> {
    let mut m = Manifest {
        format: FORMAT,
        app: app.into(),
        created: util::iso_utc(now_ms),
        ..Default::default()
    };
    let mut entries = Vec::new();
    let mut per: BTreeMap<&str, (u64, u64)> = BTreeMap::new();
    for rel in list_data(root) {
        let Some(item) = item_of_path(&rel) else {
            continue;
        };
        if !ids.contains(&item) || !restorable_path(&rel) || rel.ends_with(".tmp") {
            continue;
        }
        let data = std::fs::read(root.join(&rel)).map_err(|e| format!("cannot read {rel}: {e}"))?;
        let s = per.entry(item).or_default();
        s.0 += 1;
        s.1 += data.len() as u64;
        m.files.push((rel.clone(), data.len() as u64, item.into()));
        entries.push(Entry {
            name: format!("data/{rel}"),
            data,
        });
    }
    for id in ids {
        let (f, b) = per.get(id).copied().unwrap_or_default();
        m.items.push((id.to_string(), f, b));
    }
    let mut all = vec![Entry {
        name: MANIFEST.into(),
        data: write_manifest(&m).into_bytes(),
    }];
    all.extend(entries);
    Ok((zip_pack(&all), m))
}

/// Read and check a backup: its entries and manifest.
pub fn open(
    bytes: &[u8],
    this_app: &str,
) -> Result<(Vec<Entry>, Manifest, Option<String>), String> {
    let entries = zip_unpack(bytes, &Limits::default())?;
    let man = entries
        .iter()
        .find(|e| e.name == MANIFEST)
        .and_then(|e| parse_manifest(&String::from_utf8_lossy(&e.data)))
        .ok_or("the backup has no readable manifest")?;
    let warn = check_version(&man, this_app)?;
    check_manifest(&man, &entries)?;
    Ok((entries, man, warn))
}

/// Merge keeps what exists and adds what is missing; Replace writes the
/// archive's copy over it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Merge,
    Replace,
}

/// One step of a restore.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanOp {
    pub name: String,
    pub write: bool,
    pub existed: bool,
}

/// The files of the ticked items. `existing`: the data-folder paths that
/// exist now.
pub fn plan_restore(
    m: &Manifest,
    ids: &BTreeSet<String>,
    mode: Mode,
    existing: &BTreeSet<String>,
) -> Vec<PlanOp> {
    m.files
        .iter()
        .filter(|(n, _, item)| {
            ids.contains(item) && restorable_path(n) && item_of_path(n) == Some(item.as_str())
        })
        .map(|(n, _, _)| {
            let ex = existing.contains(n);
            PlanOp {
                name: n.clone(),
                write: !(mode == Mode::Merge && ex),
                existed: ex,
            }
        })
        .collect()
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ExtractReport {
    pub written: usize,
    pub skipped: usize,
    pub errors: Vec<String>,
}

/// Write the plan into the data folder (`dry_run`: only report). Each target
/// stays inside `root` (no linked parent folders), each file is written
/// atomically.
pub fn extract_to(root: &Path, entries: &[Entry], plan: &[PlanOp], dry_run: bool) -> ExtractReport {
    let mut rep = ExtractReport::default();
    let by: BTreeMap<&str, &Entry> = entries.iter().map(|e| (e.name.as_str(), e)).collect();
    let root_c = std::fs::canonicalize(root).unwrap_or_else(|_| root.to_owned());
    for op in plan {
        if !op.write {
            rep.skipped += 1;
            continue;
        }
        if !restorable_path(&op.name) {
            rep.errors.push(format!("{}: may not be restored", op.name));
            continue;
        }
        let Some(e) = by.get(format!("data/{}", op.name).as_str()) else {
            rep.errors.push(format!("{}: not in the backup", op.name));
            continue;
        };
        let target: PathBuf = op
            .name
            .split('/')
            .fold(root.to_owned(), |p, part| p.join(part));
        // no part of the way may be a link that leads out
        let mut cur = root.to_owned();
        let mut linked = false;
        for part in op.name.split('/') {
            cur = cur.join(part);
            if std::fs::symlink_metadata(&cur).is_ok_and(|md| md.file_type().is_symlink()) {
                linked = true;
                break;
            }
        }
        if linked {
            rep.errors
                .push(format!("{}: a linked folder is in the way", op.name));
            continue;
        }
        if dry_run {
            rep.written += 1;
            continue;
        }
        match util::write_atomic(&target, &e.data) {
            Ok(()) => {
                let inside = std::fs::canonicalize(&target).is_ok_and(|t| t.starts_with(&root_c));
                if inside {
                    rep.written += 1;
                } else {
                    let _ = std::fs::remove_file(&target);
                    rep.errors
                        .push(format!("{}: outside the data folder", op.name));
                }
            }
            Err(err) => rep.errors.push(format!("{}: {err}", op.name)),
        }
    }
    rep
}

/// onair-auto-YYYYMMDD-HHMMSS.onairbackup (UTC).
pub fn auto_backup_name(epoch_s: i64) -> String {
    format!(
        "onair-auto-{}{EXT}",
        util::stamp(epoch_s.saturating_mul(1000))
    )
}

pub fn is_auto_backup_name(n: &str) -> bool {
    n.strip_prefix("onair-auto-")
        .and_then(|r| r.strip_suffix(EXT))
        .is_some_and(|s| {
            s.len() == 15
                && s.as_bytes()[8] == b'-'
                && s.bytes()
                    .enumerate()
                    .all(|(i, b)| i == 8 || b.is_ascii_digit())
        })
}

pub fn auto_backup_due(last: i64, now: i64, days: i64) -> bool {
    let days = days.max(1);
    last <= 0 || (now >= last && now - last >= days * 86_400)
}

/// The automatic backups to delete so that `keep` newest remain.
pub fn auto_backups_to_delete(names: &[String], keep: usize) -> Vec<String> {
    let mut a: Vec<String> = names
        .iter()
        .filter(|n| is_auto_backup_name(n))
        .cloned()
        .collect();
    a.sort();
    let keep = keep.max(1);
    if a.len() > keep {
        a.truncate(a.len() - keep);
        a
    } else {
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::TempDir;

    fn e(n: &str, d: &[u8]) -> Entry {
        Entry {
            name: n.into(),
            data: d.to_vec(),
        }
    }

    #[test]
    fn zip_round_trip_and_crc() {
        let v = vec![
            e("a.txt", b"hello"),
            e("dir/b.bin", &[0u8, 1, 2, 255]),
            e("empty", b""),
        ];
        let z = zip_pack(&v);
        assert_eq!(zip_unpack(&z, &Limits::default()).unwrap(), v);
        // the known CRC-32 of "hello"
        assert_eq!(crc32fast::hash(b"hello"), 0x3610_a686);
        // a changed byte of data
        let mut bad = z.clone();
        let p = bad.windows(5).position(|w| w == b"hello").unwrap();
        bad[p] = b'j';
        assert!(
            zip_unpack(&bad, &Limits::default())
                .unwrap_err()
                .contains("checksum")
        );
        // truncation, garbage, empty
        assert!(zip_unpack(&z[..z.len() - 5], &Limits::default()).is_err());
        assert!(zip_unpack(b"nonsense", &Limits::default()).is_err());
        assert!(
            zip_unpack(&zip_pack(&[]), &Limits::default())
                .unwrap()
                .is_empty()
        );
        // limits
        let lim = Limits {
            max_entry_bytes: 4,
            ..Default::default()
        };
        assert!(zip_unpack(&z, &lim).is_err());
    }

    #[test]
    fn zip_refusals() {
        assert!(
            zip_unpack(&zip_pack(&[e("../x", b"1")]), &Limits::default())
                .unwrap_err()
                .contains("unsafe")
        );
        assert!(zip_unpack(&zip_pack(&[e("/abs", b"1")]), &Limits::default()).is_err());
        assert!(
            zip_unpack(&zip_pack(&[e("a", b"1"), e("a", b"2")]), &Limits::default())
                .unwrap_err()
                .contains("twice")
        );
        // a compressed entry: change the method in both headers
        let mut z = zip_pack(&[e("a", b"1")]);
        z[8] = 8;
        let cd = z
            .windows(4)
            .position(|w| w == [0x50, 0x4b, 0x01, 0x02])
            .unwrap();
        z[cd + 10] = 8;
        assert!(
            zip_unpack(&z, &Limits::default())
                .unwrap_err()
                .contains("compressed")
        );
        let mut z = zip_pack(&[e("a", b"1")]);
        z[cd + 8] |= 1;
        assert!(
            zip_unpack(&z, &Limits::default())
                .unwrap_err()
                .contains("encrypted")
        );
    }

    #[test]
    fn paths() {
        assert!(safe_rel_path("a/b.json", 240));
        for bad in [
            "", "/a", "\\a", "a//b", "a/../b", "./a", "a.", "a ", "c:x", "a\\b", "a\u{1}",
        ] {
            assert!(!safe_rel_path(bad, 240), "{bad:?}");
        }
        assert!(restorable_path("memories.json"));
        for bad in [
            "plugins/x.json",
            "x.dll",
            "a/b.SO",
            "lib.so.1",
            "run.sh",
            "x.onairtmp",
        ] {
            assert!(!restorable_path(bad), "{bad}");
        }
        assert_eq!(item_of_path("history/2026-01-01.jsonl"), Some("history"));
        assert_eq!(item_of_path("my.onairpreset"), Some("presets"));
        assert_eq!(item_of_path("sub/my.onairpreset"), None);
        assert_eq!(item_of_path("history/"), None);
        assert_eq!(item_of_path("other.txt"), None);
    }

    #[test]
    fn create_and_restore() {
        let src = TempDir::new("bk-src");
        let r = src.path();
        std::fs::write(r.join("memories.json"), b"{\"memories\":[]}").unwrap();
        std::fs::create_dir_all(r.join("history")).unwrap();
        std::fs::write(r.join("history/2026-01-01.jsonl"), b"{}\n").unwrap();
        std::fs::write(r.join("presets.json"), b"P").unwrap();
        std::fs::write(r.join("unrelated.txt"), b"x").unwrap();
        let (bytes, man) = create(r, &["memories", "history"], "0.1.0", 0).unwrap();
        assert_eq!(man.files.len(), 2);
        let (entries, m2, warn) = open(&bytes, "0.1.0").unwrap();
        assert!(warn.is_none());
        assert_eq!(m2, man);
        assert_eq!(parse_manifest(&write_manifest(&man)), Some(man.clone()));

        let dst = TempDir::new("bk-dst");
        std::fs::write(dst.path().join("memories.json"), b"mine").unwrap();
        let existing: BTreeSet<String> = list_data(dst.path()).into_iter().collect();
        let ids: BTreeSet<String> = ["memories".to_string(), "history".into()].into();
        let plan = plan_restore(&m2, &ids, Mode::Merge, &existing);
        let rep = extract_to(dst.path(), &entries, &plan, true);
        assert_eq!((rep.written, rep.skipped), (1, 1));
        assert!(!dst.path().join("history").exists());
        let rep = extract_to(dst.path(), &entries, &plan, false);
        assert_eq!((rep.written, rep.skipped), (1, 1), "{:?}", rep.errors);
        assert_eq!(
            std::fs::read(dst.path().join("memories.json")).unwrap(),
            b"mine"
        );
        let plan = plan_restore(&m2, &ids, Mode::Replace, &existing);
        extract_to(dst.path(), &entries, &plan, false);
        assert_eq!(
            std::fs::read(dst.path().join("memories.json")).unwrap(),
            b"{\"memories\":[]}"
        );
        assert_eq!(
            std::fs::read(dst.path().join("history/2026-01-01.jsonl")).unwrap(),
            b"{}\n"
        );
    }

    #[test]
    fn manifest_checks_and_versions() {
        let src = TempDir::new("bk-man");
        std::fs::write(src.path().join("memories.json"), b"m").unwrap();
        let (bytes, _) = create(src.path(), &["memories"], "1.2.0", 0).unwrap();
        let (mut entries, man, _) = open(&bytes, "1.2.0").unwrap();
        // an extra entry that the manifest does not list
        entries.push(e("data/plugins/evil.dll", b"x"));
        assert!(check_manifest(&man, &entries).is_err());
        let mut m = man.clone();
        m.files
            .push(("plugins/evil.dll".into(), 1, "memories".into()));
        assert!(
            check_manifest(&m, &entries)
                .unwrap_err()
                .contains("may not")
        );
        let mut m = man.clone();
        m.format = 2;
        assert!(check_version(&m, "1.0").is_err());
        assert!(check_version(&man, "1.1.9").unwrap().is_some());
        assert!(check_version(&man, "1.10").unwrap().is_none());
        assert!(compare_versions("1.10.0", "1.9").is_gt());
        assert!(open(b"junk", "1").is_err());
    }

    #[test]
    fn auto_backups() {
        assert_eq!(
            auto_backup_name(1_792_658_400),
            "onair-auto-20261022-084000.onairbackup"
        );
        assert!(is_auto_backup_name(
            "onair-auto-20261022-084000.onairbackup"
        ));
        assert!(!is_auto_backup_name("mine.onairbackup"));
        assert!(auto_backup_due(0, 5, 7));
        assert!(!auto_backup_due(100, 50, 1));
        assert!(auto_backup_due(1, 86_401, 1));
        let names: Vec<String> = (1..=5)
            .map(|d| auto_backup_name(d * 86_400))
            .chain(["mine.onairbackup".to_string()])
            .collect();
        let del = auto_backups_to_delete(&names, 2);
        assert_eq!(del.len(), 3);
        assert_eq!(del[0], auto_backup_name(86_400));
    }
}
