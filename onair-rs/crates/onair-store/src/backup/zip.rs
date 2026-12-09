// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
