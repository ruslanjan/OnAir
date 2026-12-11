// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
            "This backup was made by a newer RustyAirSDR (backup format {}); update RustyAirSDR to restore it.",
            m.format
        ));
    }
    if m.format < 1 {
        return Err("Not a RustyAirSDR backup.".into());
    }
    if !m.app.is_empty() && compare_versions(&m.app, this_app).is_gt() {
        return Ok(Some(format!(
            "This backup is from RustyAirSDR {}, newer than this {this_app}. Some data may not be understood.",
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

/// rustyairsdr-auto-YYYYMMDD-HHMMSS.onairbackup (UTC).
pub fn auto_backup_name(epoch_s: i64) -> String {
    format!(
        "rustyairsdr-auto-{}{EXT}",
        util::stamp(epoch_s.saturating_mul(1000))
    )
}

pub fn is_auto_backup_name(n: &str) -> bool {
    n.strip_prefix("rustyairsdr-auto-")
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
