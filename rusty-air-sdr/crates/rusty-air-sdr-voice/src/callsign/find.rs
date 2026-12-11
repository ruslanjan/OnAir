// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The ICAO designator of a telephony name ("speedbird" > "BAW"); lower
/// case input; None when it is not in the table.
pub fn telephony_to_icao(name: &str) -> Option<&'static str> {
    TEL.iter().find(|(n, _)| *n == name).map(|(_, i)| *i)
}

/// Number of distinct telephony names.
pub fn telephony_count() -> usize {
    let mut v: Vec<&str> = TEL.iter().map(|t| t.0).collect();
    v.sort_unstable();
    v.dedup();
    v.len()
}

fn words(text: &str) -> Vec<Word> {
    let mut v = Vec::new();
    let (mut cur, mut raw) = (String::new(), String::new());
    let b: Vec<char> = text.chars().collect();
    for (i, &c) in b.iter().enumerate() {
        if c.is_ascii_alphanumeric() {
            cur.push(c.to_ascii_lowercase());
            raw.push(c);
        } else if c == '\''
            && !cur.is_empty()
            && b.get(i + 1).is_some_and(|n| n.is_ascii_alphabetic())
        {
            // "x'ray" style: dropped
        } else if !cur.is_empty() {
            v.push(Word {
                w: std::mem::take(&mut cur),
                raw: std::mem::take(&mut raw),
            });
        }
    }
    if !cur.is_empty() {
        v.push(Word { w: cur, raw });
    }
    // "x ray" > "xray"
    let mut i = 0;
    while i + 1 < v.len() {
        if v[i].w == "x" && v[i + 1].w == "ray" {
            v[i] = Word {
                w: "xray".into(),
                raw: "xray".into(),
            };
            v.remove(i + 1);
        }
        i += 1;
    }
    v
}

fn is_digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

fn lookup(t: &[(&str, &'static str)], x: &str) -> Option<&'static str> {
    t.iter().find(|p| p.0 == x).map(|p| p.1)
}

/// A run of digits spoken as words or written, at word i: (words used, digits).
fn read_digits(w: &[Word], i: usize, max: usize) -> (usize, String) {
    let mut used = 0;
    let mut out = String::new();
    while i + used < w.len() && out.len() < max {
        let x = &w[i + used].w;
        let mut take = 1;
        let mut d = String::new();
        if is_digits(x) && out.len() + x.len() <= max {
            d = x.clone();
        } else if let Some(v) = lookup(DIGIT, x).or_else(|| lookup(TEENS, x)) {
            d = v.into();
        } else if let Some(t) = lookup(TENS, x) {
            d = t.into();
            if let Some(n) = w.get(i + used + 1)
                && let Some(u) = lookup(DIGIT, &n.w).filter(|u| *u != "0")
            {
                d.push_str(u); // "twenty three"
                take = 2;
            }
            if take == 1 {
                d.push('0');
            }
        }
        if d.is_empty() || out.len() + d.len() > max {
            break;
        }
        out.push_str(&d);
        used += take;
    }
    (used, out)
}

/// A letter spoken as a phonetic word, or written alone (not "a" or "i").
fn read_letter(x: &str) -> Option<char> {
    if let Some(p) = PHON.iter().find(|p| p.0 == x) {
        return Some(p.1);
    }
    let mut c = x.chars();
    match (c.next(), c.next()) {
        (Some(ch), None) if ch.is_ascii_alphabetic() && x != "a" && x != "i" => {
            Some(ch.to_ascii_uppercase())
        }
        _ => None,
    }
}

fn prefix_ok(s: &str) -> bool {
    REG_PREFIX.iter().any(|p| s.starts_with(p))
}

fn strip_zeros(n: &mut String) {
    while n.len() > 1 && n.starts_with('0') {
        n.remove(0);
    }
}

/// Every callsign in the text, in order of appearance.
pub fn find_callsigns(text: &str) -> Vec<CallsignHit> {
    let w = words(text);
    let nw = w.len();
    let mut used = vec![false; nw];
    let mut hits = Vec::new();
    let mut add = |kind, key: String, a: usize, b: usize, used: &mut Vec<bool>| {
        let spoken = w[a..b]
            .iter()
            .map(|x| x.raw.as_str())
            .collect::<Vec<_>>()
            .join(" ");
        hits.push(CallsignHit {
            kind,
            key,
            spoken,
            first_word: a,
            last_word: b - 1,
            n_words: nw,
        });
        used[a..b].iter_mut().for_each(|u| *u = true);
    };
    let mut i = 0;
    while i < nw {
        if used[i] {
            i += 1;
            continue;
        }
        // 1. telephony name (two words first)
        let mut icao: Option<String> = None;
        let mut name_words = 0;
        if i + 1 < nw
            && let Some(c) = telephony_to_icao(&format!("{} {}", w[i].w, w[i + 1].w))
        {
            icao = Some(c.into());
            name_words = 2;
        }
        if icao.is_none()
            && let Some(c) = telephony_to_icao(&w[i].w)
        {
            icao = Some(c.into());
            name_words = 1;
        }
        let mut at = i + name_words;
        // 2. an ICAO designator as written: "DLH 123", "DLH123"
        if icao.is_none() && w[i].raw.len() >= 3 {
            let r = &w[i].raw;
            let k = r.bytes().take_while(|c| c.is_ascii_uppercase()).count();
            if k == 3 && (r.len() == 3 || r.as_bytes()[3].is_ascii_digit()) {
                if r.len() > 3 {
                    let tail = &r[3..];
                    let d = tail
                        .bytes()
                        .take(4)
                        .take_while(|c| c.is_ascii_digit())
                        .count();
                    let mut num = tail[..d].to_owned();
                    let suf = &tail[d..];
                    strip_zeros(&mut num);
                    if !num.is_empty()
                        && suf.len() <= 2
                        && suf.bytes().all(|c| c.is_ascii_uppercase())
                    {
                        add(
                            CallsignKind::Flight,
                            format!("{}{num}{suf}", &r[..3]),
                            i,
                            i + 1,
                            &mut used,
                        );
                        i += 1;
                        continue;
                    }
                } else {
                    icao = Some(r.clone());
                    name_words = 1;
                    at = i + 1;
                }
            }
        }
        if let Some(code) = &icao
            && name_words > 0
        {
            let (n, mut num) = read_digits(&w, at, 4);
            if n > 0 {
                let mut end = at + n;
                let mut suf = String::new();
                for _ in 0..2 {
                    if end >= nw || used[end] {
                        break;
                    }
                    let Some(l) = read_letter(&w[end].w) else {
                        break;
                    };
                    suf.push(l);
                    end += 1;
                }
                strip_zeros(&mut num);
                add(
                    CallsignKind::Flight,
                    format!("{code}{num}{suf}"),
                    i,
                    end,
                    &mut used,
                );
                i = end;
                continue;
            }
        }
        // 3. a written registration: N123AB
        {
            let r = w[i].raw.as_bytes();
            if (3..=6).contains(&r.len()) && r[0] == b'N' && r[1].is_ascii_digit() {
                let d = 1 + r[1..].iter().take_while(|c| c.is_ascii_digit()).count();
                let ok =
                    d <= 5 && r[d..].iter().all(|c| c.is_ascii_alphabetic()) && r.len() - d <= 2;
                if ok {
                    add(
                        CallsignKind::Reg,
                        w[i].raw.to_ascii_uppercase(),
                        i,
                        i + 1,
                        &mut used,
                    );
                    i += 1;
                    continue;
                }
            }
        }
        // 4. a spoken registration: "november one two three alpha bravo", or a country prefix
        {
            let mut reg = String::new();
            let mut j = i;
            while j < nw && reg.len() < 6 && !used[j] {
                let (n, d) = read_digits(&w, j, 6 - reg.len());
                if n > 0 {
                    reg.push_str(&d);
                    j += n;
                    continue;
                }
                let Some(l) = read_letter(&w[j].w) else { break };
                reg.push(l);
                j += 1;
            }
            if j > i {
                let rb = reg.as_bytes();
                let nreg = rb.len() >= 3
                    && rb[0] == b'N'
                    && rb[1].is_ascii_digit()
                    && w[i].w == "november";
                if nreg {
                    let d = 1 + rb[1..].iter().take_while(|c| c.is_ascii_digit()).count();
                    if rb.len() - d <= 2 {
                        add(CallsignKind::Reg, reg, i, j, &mut used);
                        i = j;
                        continue;
                    }
                } else if reg.len() >= 5 && j - i >= 4 && prefix_ok(&reg) {
                    let phon = w[i..j].iter().any(|x| PHON.iter().any(|p| p.0 == x.w));
                    if phon {
                        add(CallsignKind::Reg, reg, i, j, &mut used);
                        i = j;
                        continue;
                    }
                }
            }
        }
        i += 1;
    }
    hits
}

/// "ATC" when the message starts with the callsign (the controller calls),
/// "Aircraft" when it ends with it (a read-back signs off), "" otherwise.
pub fn guess_speaker(hits: &[CallsignHit]) -> &'static str {
    let (Some(a), Some(z)) = (hits.first(), hits.last()) else {
        return "";
    };
    if a.first_word <= 1 {
        "ATC"
    } else if z.last_word + 2 >= z.n_words {
        "Aircraft"
    } else {
        ""
    }
}
