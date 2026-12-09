// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Callsigns in spoken text (port of the C++ `transcribe/callsign`):
//! "Lufthansa one two three alpha" > DLH123A, "november one two three alpha
//! bravo" > N123AB, "Speedbird 4 7 2" > BAW472, "hotel bravo alpha lima
//! charlie" > HBALC. Speech engines write numbers as digits or as words, so
//! both are read. The keys are upper case, with no dashes and no leading
//! zeros of the flight number, so they compare with ADS-B callsigns and
//! registrations directly. Pure text rules.

/// One callsign found in a text.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CallsignHit {
    pub kind: CallsignKind,
    /// "DLH123", "N123AB", "HBALC"
    pub key: String,
    /// What was read: "Lufthansa one two three alpha".
    pub spoken: String,
    /// Index of its first and last word (words are runs of letters and digits).
    pub first_word: usize,
    pub last_word: usize,
    /// Words in the text.
    pub n_words: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CallsignKind {
    Flight,
    Reg,
}

/// Radio names of airlines (ICAO Doc 8585 telephony designators).
const TEL: &[(&str, &str)] = &[
    ("lufthansa", "DLH"),
    ("speedbird", "BAW"),
    ("ryanair", "RYR"),
    ("easy", "EZY"),
    ("easyjet", "EZY"),
    ("emirates", "UAE"),
    ("air france", "AFR"),
    ("airfrans", "AFR"),
    ("klm", "KLM"),
    ("delta", "DAL"),
    ("american", "AAL"),
    ("united", "UAL"),
    ("cactus", "AWE"),
    ("skywest", "SKW"),
    ("qatari", "QTR"),
    ("etihad", "ETD"),
    ("turkish", "THY"),
    ("wizz", "WZZ"),
    ("wizz air", "WZZ"),
    ("eurowings", "EWG"),
    ("finnair", "FIN"),
    ("finn air", "FIN"),
    ("scandinavian", "SAS"),
    ("swiss", "SWR"),
    ("austrian", "AUA"),
    ("iberia", "IBE"),
    ("vueling", "VLG"),
    ("itarrow", "ITY"),
    ("shamrock", "EIN"),
    ("virgin", "VIR"),
    ("jetblue", "JBU"),
    ("jet blue", "JBU"),
    ("southwest", "SWA"),
    ("fedex", "FDX"),
    ("ups", "UPS"),
    ("cargolux", "CLX"),
    ("air baltic", "BTI"),
    ("airbaltic", "BTI"),
    ("baltic", "BTI"),
    ("lot", "LOT"),
    ("ethiopian", "ETH"),
    ("saudia", "SVA"),
    ("saudi", "SVA"),
    ("gulf air", "GFA"),
    ("gulf", "GFA"),
    ("oman air", "OMA"),
    ("kuwaiti", "KAC"),
    ("arabia", "ABY"),
    ("flydubai", "FDB"),
    ("fly dubai", "FDB"),
    ("skydubai", "FZA"),
    ("sky dubai", "FZA"),
    ("air india", "AIC"),
    ("indigo", "IGO"),
    ("singapore", "SIA"),
    ("cathay", "CPA"),
    ("qantas", "QFA"),
    ("korean air", "KAL"),
    ("japan air", "JAL"),
    ("all nippon", "ANA"),
    ("air canada", "ACA"),
    ("rouge", "ROU"),
    ("westjet", "WJA"),
    ("nor shuttle", "NAX"),
    ("norwegian", "NAX"),
    ("nordic", "NSZ"),
    ("transavia", "TRA"),
    ("tui", "TUI"),
    ("tui fly", "TUI"),
    ("jet2", "EXS"),
    ("channex", "EXS"),
    ("brussels", "BEL"),
    ("sabena", "BEL"),
    ("tap", "TAP"),
    ("air portugal", "TAP"),
    ("aegean", "AEE"),
    ("alitalia", "AZA"),
    ("neos", "NOS"),
    ("condor", "CFG"),
    ("discover", "DLA"),
    ("edelweiss", "EDW"),
    ("luxair", "LGL"),
    ("lux", "LGL"),
    ("aurigny", "AUR"),
    ("loganair", "LOG"),
    ("citiflyer", "CFE"),
    ("flybe", "BEE"),
    ("blue islands", "BCI"),
    ("smartlynx", "ESD"),
    ("smart lynx", "ESD"),
    ("avion express", "AEX"),
    ("get jet", "GJT"),
    ("getjet", "GJT"),
    ("dhl", "DHK"),
    ("euro cargo", "BCS"),
    ("ascend", "ASD"),
    ("atlas", "GTI"),
    ("giant", "GTI"),
    ("sunrise", "TVS"),
    ("travel service", "TVS"),
    ("czech", "CSA"),
    ("slovak", "SQ"),
    ("malev", "MAH"),
    ("carpatair", "KRP"),
    ("tarom", "ROT"),
    ("bulgaria air", "LZB"),
    ("balkan", "LZB"),
    ("croatia", "CTN"),
    ("adria", "ADR"),
    ("air serbia", "ASL"),
    ("jat", "JAT"),
    ("blue air", "BMS"),
    ("egyptair", "MSR"),
    ("royal jordanian", "RJA"),
    ("jordanian", "RJA"),
    ("middle east", "MEA"),
    ("cedar jet", "MEA"),
    ("el al", "ELY"),
    ("israeli", "ELY"),
    ("pegasus", "PGT"),
    ("sunexpress", "SXS"),
    ("sun express", "SXS"),
    ("anadolu", "AJA"),
    ("azerbaijan", "AHY"),
    ("aeroflot", "AFL"),
    ("fly arystan", "FAS"),
    ("air astana", "KZR"),
    ("astanaline", "KZR"),
    ("uzbek", "UZB"),
    ("jazeera", "JZR"),
    ("salam air", "OMS"),
    ("air arabia", "ABY"),
    ("air ethiopia", "ETH"),
    ("kenya", "KQA"),
    ("springbok", "SAA"),
    ("safair", "SFR"),
    ("airlink", "LNK"),
    ("royal air maroc", "RAM"),
    ("air algerie", "DAH"),
    ("tunisair", "TAR"),
    ("nigeria", "NGA"),
    ("air france", "AFR"),
    ("hop", "HOP"),
    ("corsair", "CRL"),
    ("french blue", "FBU"),
    ("air europa", "AEA"),
    ("europa", "AEA"),
    ("binter", "IBB"),
    ("canaryfly", "IBB"),
    ("air nostrum", "ANE"),
    ("volotea", "VOE"),
    ("level", "LVL"),
    ("canada", "ACA"),
    ("alaska", "ASA"),
    ("hawaiian", "HAL"),
    ("spirit wings", "NKS"),
    ("frontier flight", "FFT"),
    ("jetblue", "JBU"),
    ("allegiant", "AAY"),
    ("sun country", "SCX"),
    ("envoy", "ENY"),
    ("republic", "RPA"),
    ("compass rose", "CPZ"),
    ("speedbird", "BAW"),
    ("shuttle america", "SCX"),
    ("mesa", "ASH"),
    ("air wisconsin", "AWI"),
    ("endeavor", "EDV"),
    ("piedmont", "PDT"),
    ("psa", "JIA"),
    ("cargo", "CRG"),
    ("fedex", "FDX"),
    ("bluedart", "BDA"),
    ("nippon cargo", "NCA"),
    ("cargolux italia", "CLX"),
    ("silkway", "AZG"),
    ("silk way", "AZG"),
    ("ethiopian cargo", "ETH"),
    ("qatari cargo", "QAC"),
    ("emirates sky cargo", "UAE"),
    ("emirates skycargo", "UAE"),
];

const PHON: &[(&str, char)] = &[
    ("alpha", 'A'),
    ("alfa", 'A'),
    ("bravo", 'B'),
    ("charlie", 'C'),
    ("delta", 'D'),
    ("echo", 'E'),
    ("foxtrot", 'F'),
    ("golf", 'G'),
    ("hotel", 'H'),
    ("india", 'I'),
    ("juliet", 'J'),
    ("juliett", 'J'),
    ("kilo", 'K'),
    ("lima", 'L'),
    ("mike", 'M'),
    ("november", 'N'),
    ("oscar", 'O'),
    ("papa", 'P'),
    ("quebec", 'Q'),
    ("romeo", 'R'),
    ("sierra", 'S'),
    ("tango", 'T'),
    ("uniform", 'U'),
    ("victor", 'V'),
    ("whiskey", 'W'),
    ("whisky", 'W'),
    ("xray", 'X'),
    ("yankee", 'Y'),
    ("zulu", 'Z'),
];

const DIGIT: &[(&str, &str)] = &[
    ("zero", "0"),
    ("one", "1"),
    ("two", "2"),
    ("three", "3"),
    ("tree", "3"),
    ("four", "4"),
    ("fower", "4"),
    ("five", "5"),
    ("fife", "5"),
    ("six", "6"),
    ("seven", "7"),
    ("eight", "8"),
    ("nine", "9"),
    ("niner", "9"),
];
const TEENS: &[(&str, &str)] = &[
    ("ten", "10"),
    ("eleven", "11"),
    ("twelve", "12"),
    ("thirteen", "13"),
    ("fourteen", "14"),
    ("fifteen", "15"),
    ("sixteen", "16"),
    ("seventeen", "17"),
    ("eighteen", "18"),
    ("nineteen", "19"),
];
const TENS: &[(&str, &str)] = &[
    ("twenty", "2"),
    ("thirty", "3"),
    ("forty", "4"),
    ("fifty", "5"),
    ("sixty", "6"),
    ("seventy", "7"),
    ("eighty", "8"),
    ("ninety", "9"),
];

/// Registration prefixes a spoken letters-only registration is accepted with.
const REG_PREFIX: &[&str] = &[
    "G", "D", "F", "I", "EI", "HB", "OO", "PH", "OE", "SE", "LN", "OY", "OH", "ES", "YL", "LY",
    "SP", "OK", "OM", "HA", "YR", "LZ", "TC", "SX", "EC", "CS", "A6", "A7", "HZ", "VH", "ZS", "JA",
    "VT", "9V", "9H", "RA", "UR", "4X", "SU", "YK", "9K", "A9", "S2",
];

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

struct Word {
    w: String,
    raw: String,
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

#[cfg(test)]
mod tests {
    use super::*;

    fn keys(t: &str) -> Vec<String> {
        find_callsigns(t).into_iter().map(|h| h.key).collect()
    }

    #[test]
    fn flights() {
        // "level" is also the telephony name of an airline (as in the C++ table)
        assert_eq!(
            keys("Lufthansa one two three alpha, climb flight level 340")[0],
            "DLH123A"
        );
        assert_eq!(keys("Speedbird 4 7 2 contact London"), ["BAW472"]);
        assert_eq!(keys("wizz air twenty three zero five"), ["WZZ2305"]);
        assert_eq!(keys("ryanair zero zero seven"), ["RYR7"]);
        assert_eq!(keys("DLH123 and DLH 045 and abc12"), ["DLH123", "DLH45"]);
        assert_eq!(keys("easy niner tree x ray"), ["EZY93X"]);
    }

    #[test]
    fn registrations() {
        assert_eq!(
            keys("november one two three alpha bravo cleared to land"),
            ["N123AB"]
        );
        assert_eq!(keys("traffic N123AB ahead"), ["N123AB"]);
        assert_eq!(keys("hotel bravo alpha lima charlie good day"), ["HBALC"]);
        assert!(keys("the a b c d e").is_empty());
    }

    #[test]
    fn speakers_and_table() {
        let h = find_callsigns("Lufthansa one two three descend flight level one two zero");
        assert_eq!(guess_speaker(&h), "ATC");
        assert_eq!(h[0].spoken, "Lufthansa one two three");
        let h = find_callsigns("descend flight level one two zero Lufthansa one two three");
        assert_eq!(guess_speaker(&h), "Aircraft");
        assert_eq!(telephony_to_icao("speedbird"), Some("BAW"));
        assert_eq!(telephony_to_icao("nobody"), None);
        assert!(telephony_count() > 150);
        assert!(find_callsigns("").is_empty());
        let _ = find_callsigns("ünïcode ✓ twenty");
    }
}
