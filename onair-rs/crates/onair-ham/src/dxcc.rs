// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Call sign -> DXCC entity, continent, CQ and ITU zone and position,
//! without the network. The built-in table (`data/cty_builtin.dat`, from
//! the C++ `ham_dxcc_data.inc`) has about 200 entities; the user can load a
//! full country file in the `cty.dat` layout. Port of
//! `core/src/ham/ham_dxcc.cpp`.

use crate::util::{atof, atoi};
use std::collections::HashMap;
use std::sync::OnceLock;

/// The built-in country table, in the `cty.dat` layout.
pub const BUILTIN_CTY: &str = include_str!("../data/cty_builtin.dat");

/// Largest country file accepted.
const MAX_CTY: usize = 32 << 20;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct DxccEntity {
    /// The ADIF entity number; 0 when not known.
    pub adif: u32,
    pub name: String,
    pub cont: String,
    pub primary: String,
    pub cqz: u32,
    pub ituz: u32,
    /// Degrees, east positive.
    pub lat: f64,
    pub lon: f64,
    /// Hours from UTC as in the file (west positive).
    pub tz: f64,
    /// A WAE-only entity: shown, but not a DXCC entity.
    pub wae: bool,
}

#[derive(Debug, Clone, Default)]
struct Rule {
    ent: usize,
    cqz: u32,
    ituz: u32,
    pos: Option<(f64, f64)>,
    cont: String,
}

/// The result of a lookup.
#[derive(Debug, Clone, Default)]
pub struct DxccHit<'a> {
    pub entity: Option<&'a DxccEntity>,
    pub cqz: u32,
    pub ituz: u32,
    /// The matching prefix; "=CALL" for an exact-call entry.
    pub prefix: String,
    pub cont: String,
    pub lat: f64,
    pub lon: f64,
}

impl DxccHit<'_> {
    /// The DXCC award key (see [`crate::log::award_key`]); "" for none.
    pub fn key(&self) -> String {
        match self.entity {
            None => String::new(),
            Some(e) if e.wae => String::new(),
            Some(e) if e.adif > 0 => e.adif.to_string(),
            Some(e) => e.name.clone(),
        }
    }
    pub fn name(&self) -> &str {
        self.entity.map_or("", |e| e.name.as_str())
    }
}

/// The country database.
#[derive(Debug, Clone, Default)]
pub struct DxccDb {
    version: String,
    ents: Vec<DxccEntity>,
    pre: HashMap<String, Rule>,
    exact: HashMap<String, Rule>,
    max_len: usize,
}

impl DxccDb {
    /// The built-in table (read once).
    pub fn builtin() -> &'static DxccDb {
        static DB: OnceLock<DxccDb> = OnceLock::new();
        DB.get_or_init(|| DxccDb::from_cty(BUILTIN_CTY).unwrap_or_default())
    }

    /// Read a country file. Lines that start with '#' before a header are notes.
    pub fn from_cty(text: &str) -> Result<DxccDb, String> {
        let mut d = DxccDb::default();
        d.load_cty(text)?;
        Ok(d)
    }

    /// Read a country file (`cty.dat`, `wl_cty.dat`, `cty_wt_mod.dat`). On
    /// an error the old table stays.
    pub fn load_cty(&mut self, text: &str) -> Result<(), String> {
        if text.len() > MAX_CTY {
            return Err("the file is too large for a country file".into());
        }
        let text = text.strip_prefix('\u{feff}').unwrap_or(text);
        // our own note lines ("# ...") at the start of the built-in file
        let text: String = text
            .lines()
            .filter(|l| !l.trim_start().starts_with("# "))
            .collect::<Vec<_>>()
            .join("\n");
        let mut out = DxccDb::default();
        let mut p = 0;
        let t = text.as_str();
        while p < t.len() {
            let mut f: Vec<String> = Vec::with_capacity(8);
            while f.len() < 8 && p < t.len() {
                let Some(c) = t[p..].find(':') else { break };
                f.push(t[p..p + c].trim().to_owned());
                p += c + 1;
            }
            if f.len() < 8 {
                if f.is_empty() || t[p.min(t.len())..].trim().is_empty() {
                    break;
                }
                return Err("a country header is cut short".into());
            }
            let Some(semi) = t[p..].find(';') else {
                return Err(format!("the prefix list of {} has no ';'", f[0]));
            };
            let list = &t[p..p + semi];
            p += semi + 1;
            let mut e = DxccEntity {
                name: f[0].clone(),
                cqz: atoi(&f[1]).clamp(0, 99) as u32,
                ituz: atoi(&f[2]).clamp(0, 99) as u32,
                cont: f[3].to_ascii_uppercase(),
                lat: atof(&f[4]),
                lon: -atof(&f[5]),
                tz: atof(&f[6]),
                primary: f[7].to_ascii_uppercase(),
                ..DxccEntity::default()
            };
            if let Some(r) = e.primary.strip_prefix('*') {
                e.primary = r.to_owned();
                e.wae = true;
            }
            if e.primary.is_empty() {
                return Err(format!("the country {} has no primary prefix", f[0]));
            }
            let idx = out.ents.len();
            let mut toks = vec![e.primary.clone()];
            toks.extend(
                list.split(',')
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(String::from),
            );
            out.ents.push(e.clone());
            for tok in toks {
                if tok.len() == 11
                    && tok.starts_with("VER")
                    && tok[3..].bytes().all(|b| b.is_ascii_digit())
                {
                    out.version = tok[3..].to_owned();
                    continue;
                }
                if let Some(n) = tok.strip_prefix('#') {
                    out.ents[idx].adif = atoi(n).max(0) as u32;
                    continue;
                }
                let mut r = Rule {
                    ent: idx,
                    cqz: e.cqz,
                    ituz: e.ituz,
                    pos: None,
                    cont: e.cont.clone(),
                };
                let mut base = String::new();
                let mut it = tok.char_indices();
                while let Some((i, ch)) = it.next() {
                    let close = |cl: char| tok[i + 1..].find(cl).map_or(tok.len(), |e| e + i + 1);
                    let inner = |e: usize| tok.get(i + 1..e).unwrap_or("");
                    let skip_to = |e: usize, it: &mut std::str::CharIndices| {
                        while it.clone().next().is_some_and(|(j, _)| j <= e) {
                            it.next();
                        }
                    };
                    match ch {
                        '(' => {
                            let e2 = close(')');
                            r.cqz = atoi(inner(e2)).clamp(0, 99) as u32;
                            skip_to(e2, &mut it);
                        }
                        '[' => {
                            let e2 = close(']');
                            r.ituz = atoi(inner(e2)).clamp(0, 99) as u32;
                            skip_to(e2, &mut it);
                        }
                        '<' => {
                            let e2 = close('>');
                            let v = inner(e2);
                            if let Some(sl) = v.find('/') {
                                r.pos = Some((atof(v), -atof(&v[sl + 1..])));
                            }
                            skip_to(e2, &mut it);
                        }
                        '{' => {
                            let e2 = close('}');
                            r.cont = inner(e2).to_ascii_uppercase();
                            skip_to(e2, &mut it);
                        }
                        '~' => {
                            let e2 = close('~');
                            skip_to(e2, &mut it);
                        }
                        c => base.push(c.to_ascii_uppercase()),
                    }
                }
                if base.is_empty() {
                    continue;
                }
                if let Some(call) = base.strip_prefix('=') {
                    out.exact.insert(call.to_owned(), r);
                    continue;
                }
                // '?' is any letter: at most two per prefix
                let mut ex = vec![base.clone()];
                if base.matches('?').count() > 2 {
                    ex.clear();
                }
                for (k, _) in base.match_indices('?') {
                    if ex.is_empty() {
                        break;
                    }
                    let mut nx = Vec::with_capacity(ex.len() * 26);
                    for s in &ex {
                        for l in b'A'..=b'Z' {
                            let mut s2 = s.clone();
                            s2.replace_range(k..k + 1, &char::from(l).to_string());
                            nx.push(s2);
                        }
                    }
                    ex = nx;
                }
                for s in ex {
                    out.max_len = out.max_len.max(s.len());
                    out.pre.insert(s, r.clone());
                }
            }
        }
        if out.ents.is_empty() {
            return Err("no countries in the file".into());
        }
        *self = out;
        Ok(())
    }

    pub fn entities(&self) -> &[DxccEntity] {
        &self.ents
    }
    pub fn version(&self) -> &str {
        &self.version
    }
    pub fn prefix_count(&self) -> usize {
        self.pre.len() + self.exact.len()
    }
    pub fn by_adif(&self, adif: u32) -> Option<&DxccEntity> {
        self.ents.iter().find(|e| adif > 0 && e.adif == adif)
    }

    fn fill<'a>(&'a self, r: &Rule, prefix: String) -> DxccHit<'a> {
        let e = &self.ents[r.ent];
        let (lat, lon) = r.pos.unwrap_or((e.lat, e.lon));
        DxccHit {
            entity: Some(e),
            cqz: r.cqz,
            ituz: r.ituz,
            prefix,
            cont: r.cont.clone(),
            lat,
            lon,
        }
    }

    /// Look up a call sign: exact calls first, then the longest prefix.
    pub fn lookup(&self, call: &str) -> DxccHit<'_> {
        let c = call.trim().to_ascii_uppercase();
        if c.is_empty() {
            return DxccHit::default();
        }
        if let Some(r) = self.exact.get(&c) {
            return self.fill(r, format!("={c}"));
        }
        let part = prefix_part(&c);
        if part.is_empty() {
            return DxccHit::default();
        }
        if part != c
            && let Some(r) = self.exact.get(&part)
        {
            return self.fill(r, format!("={part}"));
        }
        for n in (1..=part.len().min(self.max_len)).rev() {
            if !part.is_char_boundary(n) {
                continue;
            }
            if let Some(r) = self.pre.get(&part[..n]) {
                return self.fill(r, part[..n].to_owned());
            }
        }
        DxccHit::default()
    }

    /// Fill DXCC, country, continent and zones of a QSO that does not have them.
    pub fn enrich(&self, q: &mut crate::adif::LogQso) {
        let h = self.lookup(&q.call);
        let Some(e) = h.entity else { return };
        if q.dxcc == 0 && !e.wae {
            q.dxcc = e.adif;
        }
        if q.country.is_empty() {
            q.country = e.name.clone();
        }
        if q.cont.is_empty() {
            q.cont = h.cont.clone();
        }
        if q.cqz == 0 {
            q.cqz = h.cqz;
        }
        if q.ituz == 0 {
            q.ituz = h.ituz;
        }
    }
}

/// The part of a call that decides the entity: "DL/LY1ABC" -> "DL",
/// "LY1ABC/P" -> "LY1ABC", "LY1ABC/DL" -> "DL", "K1ABC/4" -> "K4"; "" for
/// /MM and /AM.
pub fn prefix_part(call: &str) -> String {
    let c = call.trim().to_ascii_uppercase();
    let parts: Vec<&str> = c.split('/').filter(|s| !s.is_empty()).collect();
    if parts.is_empty() {
        return String::new();
    }
    const SUFFIX: &[&str] = &[
        "P", "M", "QRP", "A", "LH", "B", "R", "J", "AE", "AG", "KT", "N", "T", "X", "Q", "C",
    ];
    let mut keep = Vec::new();
    for s in &parts {
        if *s == "MM" || *s == "AM" {
            return String::new();
        }
        if !SUFFIX.contains(s) || parts.len() == 1 {
            keep.push(*s);
        }
    }
    match keep.len() {
        0 => return String::new(),
        1 => return keep[0].to_owned(),
        _ => {}
    }
    let (mut a, mut b) = (keep[0], keep[1]);
    let digit1 = |s: &str| s.len() == 1 && s.as_bytes()[0].is_ascii_digit();
    let has_digit = |s: &str| s.bytes().any(|b| b.is_ascii_digit());
    if digit1(b) {
        let d = a
            .bytes()
            .position(|c| c.is_ascii_digit())
            .unwrap_or(a.len());
        return format!("{}{b}", &a[..d]);
    }
    if digit1(a) {
        std::mem::swap(&mut a, &mut b);
    }
    if !has_digit(a) && has_digit(b) {
        return a.to_owned();
    }
    if !has_digit(b) && has_digit(a) {
        return b.to_owned();
    }
    if a.len() <= b.len() {
        a.to_owned()
    } else {
        b.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = "Sov Mil Order of Malta:   15:  28:  EU:   41.90:   -12.43:    -1.0:  1A:\n\
    1A,VER20240301;\n\
United States:            05:  08:  NA:   37.53:    91.67:     5.0:  K:\n\
    AA,AB,K,N,W,=W1AW(4)[7]<10.5/20.25>{SA}~3.0~,=K1TTT,K6(3)[6],KL7(1)[1];\n\
Canada:                   05:  09:  NA:   44.35:    78.75:     5.0:  VE:\n\
    CF,VA,VE,VO,VY9(2),VE8(1)[2];\n\
Germany:                  14:  28:  EU:   51.00:   -10.00:    -1.0:  DL:\n\
    DA,DB,DC,DD,DF,DG,DH,DJ,DK,DL,DM,DN,DO,DP,DQ,DR,Y2,Y3,Y4,Y5,Y6,Y7,Y8,Y9;\n\
European Russia:          16:  29:  EU:   55.00:   -37.00:    -3.0:  UA:\n\
    R?1,R?3(17),UA,UB,UC,UD,UE,UF,UG,UH,UI;\n\
*Test WAE Entity:         14:  27:  EU:   50.00:     0.00:     0.0:  *TT:\n\
    TT;\n";

    fn name(d: &DxccDb, c: &str) -> String {
        d.lookup(c).name().to_owned()
    }

    #[test]
    fn sample_file() {
        let d = DxccDb::from_cty(SAMPLE).unwrap();
        assert_eq!(d.entities().len(), 6);
        assert_eq!(d.version(), "20240301");
        let h = d.lookup("DL1ABC");
        assert!(
            h.name() == "Germany"
                && h.cqz == 14
                && h.ituz == 28
                && h.cont == "EU"
                && h.prefix == "DL"
        );
        assert!(h.entity.unwrap().lon > 9.9);
        let h = d.lookup("K1ABC");
        assert!(h.name() == "United States" && h.cqz == 5 && h.prefix == "K" && h.lon < -91.0);
        let h = d.lookup("KL7ABC");
        assert!(h.cqz == 1 && h.ituz == 1 && h.prefix == "KL7");
        let h = d.lookup("K6XYZ");
        assert!(h.cqz == 3 && h.ituz == 6);
        let h = d.lookup("VE8AB");
        assert!(h.name() == "Canada" && h.cqz == 1 && h.ituz == 2);
        let h = d.lookup("VY9AB");
        assert!(h.cqz == 2 && h.ituz == 9);
        let h = d.lookup("W1AW");
        assert!(h.prefix == "=W1AW" && h.cqz == 4 && h.ituz == 7 && h.cont == "SA");
        assert!(h.lat > 10.4 && h.lat < 10.6 && h.lon < -20.2);
        assert_eq!(d.lookup("K1TTT").prefix, "=K1TTT");
        assert_eq!(d.lookup("K1TTTA").prefix, "K");
        assert_eq!(d.lookup("w1aw").prefix, "=W1AW");
        let h = d.lookup("W2ABC");
        assert!(h.cont == "NA" && h.lat > 37.0 && h.lat < 38.0);
        assert_eq!(name(&d, "W1AW/VE3"), "Canada");
        assert_eq!(name(&d, "VE3/W1AW"), "Canada");
        assert_eq!(name(&d, "DL/W1AW"), "Germany");
        assert_eq!(name(&d, "W1AW/DL"), "Germany");
        for c in ["DL1ABC/P", "DL1ABC/M", "DL1ABC/QRP"] {
            assert_eq!(name(&d, c), "Germany");
        }
        assert_eq!(d.lookup("W1AW/P").prefix, "=W1AW");
        for c in [
            "DL1ABC/MM",
            "W1AW/MM",
            "W1AW/AM",
            "",
            "   ",
            "/",
            "ZZ9ZZ",
            "RA2AA",
        ] {
            assert!(d.lookup(c).entity.is_none(), "{c}");
        }
        assert_eq!(d.lookup("K1ABC/4").prefix, "K");
        assert_eq!(name(&d, "RA1AA"), "European Russia");
        assert_eq!(d.lookup("RZ3AA").cqz, 17);
        let h = d.lookup("TT1X");
        assert!(h.entity.unwrap().wae && h.key().is_empty());
        assert_eq!(d.lookup("DL1ABC").key(), "Germany");

        let crlf = format!("\u{feff}{}", SAMPLE.replace('\n', "\r\n\r\n"));
        let c = DxccDb::from_cty(&crlf).unwrap();
        assert_eq!(c.entities().len(), 6);
        assert_eq!(c.lookup("W1AW").prefix, "=W1AW");
        let w = DxccDb::from_cty(
            "Fed. Rep. of Germany: 14: 28: EU: 51.00: -10.00: -1.0: DL: DL,DA,Y2;\n",
        )
        .unwrap();
        assert_eq!(w.lookup("Y21A").cont, "EU");
    }

    #[test]
    fn hostile_input() {
        for t in [
            "",
            "garbage garbage garbage",
            "Name: 1: 2: EU: 0: 0: 0: XX:\n XX",
            "Name: 1: 2: EU: 0:",
            "X: 1: 2: EU: 0: 0: 0: : ;",
            "\0\0\0\0",
        ] {
            assert!(DxccDb::from_cty(t).is_err(), "{t:?}");
        }
        let bin: String = (0..200_000u32)
            .map(|i| char::from((i * 131 + 7) as u8))
            .collect();
        let _ = DxccDb::from_cty(&bin);
        let q =
            DxccDb::from_cty("A: 1: 2: EU: 0: 0: 0: AA: ????????????,(((((,[[[[,<<<,{{{,~~~,=,;\n")
                .unwrap();
        assert!(q.prefix_count() < 100);
        assert!(q.lookup("AA1AA").entity.is_some());
        let mut big = String::from("Big: 1: 2: EU: 0: 0: 0: BB:\n");
        for i in 0..30_000 {
            big.push_str(&format!("B{i},"));
        }
        big.push_str("BX;\n");
        let mut g = DxccDb::from_cty(&big).unwrap();
        assert!(g.lookup("B777XYZ").entity.is_some());
        let huge = "x".repeat(33 << 20);
        assert!(g.load_cty(&huge).is_err());
        assert!(g.lookup("B777XYZ").entity.is_some());
    }

    #[test]
    fn builtin_table() {
        let d = DxccDb::builtin();
        assert!(d.entities().len() > 150, "{}", d.entities().len());
        let h = d.lookup("DL1ABC");
        assert_eq!(h.name(), "Germany");
        assert_eq!(d.lookup("K1ABC").key(), "291");
        assert_eq!(d.lookup("KL7AA").key(), "6");
        assert_eq!(d.lookup("VE3XX").key(), "1");
        let ly = d.lookup("LY1ABC");
        assert_eq!(ly.key(), "146", "{}", ly.name());
        let mut q = crate::adif::LogQso {
            call: "JA1XYZ".into(),
            ..Default::default()
        };
        d.enrich(&mut q);
        assert!(q.dxcc == 339 && q.cont == "AS" && q.cqz == 25, "{q:?}");
    }
}
