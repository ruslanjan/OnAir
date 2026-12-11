// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reading the saved settings so that a new version keeps them.
//!
//! Two things used to lose them. The rename to RustyAirSDR (2026-12-10)
//! changed the storage keys ("onair-settings" became
//! "rusty-air-sdr-settings"), so a new build found nothing under its key and
//! started from the defaults. And one field that a new version reads in
//! another way (a renamed enum value, a changed type) made the whole
//! settings text unreadable, so every setting went back to its default.
//!
//! [`load`] reads the new key, else the old one, and when the whole text does
//! not read it keeps every field that still reads (also inside a group such
//! as `prefs`), so one changed field costs only that field.

use crate::settings::Settings;

/// The keys of the first receiver's settings before the rename.
pub const OLD_STORAGE_KEY: &str = "onair-settings";
/// The key of the open receivers before the rename.
pub const OLD_OPEN_KEY: &str = "onair-rx-open";

/// The text under `key`, else under `old_key` (the name before the rename).
pub fn text(st: &dyn eframe::Storage, key: &str, old_key: &str) -> Option<String> {
    st.get_string(key).or_else(|| st.get_string(old_key))
}

/// The settings saved under `key` (or `old_key`); None when there are none.
pub fn load(st: &dyn eframe::Storage, key: &str, old_key: &str) -> Option<Settings> {
    parse(&text(st, key, old_key)?)
}

/// The settings of a saved text: all of it when it reads, else every field
/// that reads (the rest keep their defaults). None when nothing reads.
pub fn parse(text: &str) -> Option<Settings> {
    if let Ok(s) = ron::from_str::<Settings>(text) {
        return Some(s);
    }
    let reads = |t: &str| ron::from_str::<Settings>(t).is_ok();
    let kept = salvage(text.trim(), &|inner| inner.to_owned(), &reads)?;
    let s = ron::from_str::<Settings>(&kept).ok()?;
    log::warn!("settings: part of the saved settings did not read; the other settings were kept");
    Some(s)
}

/// The fields of the struct text `body` (`(a:1,b:(c:2))`) that read, as a
/// struct text. `wrap` puts a text of this struct in its place in the whole
/// settings; `reads` says whether a whole text reads. A field that does not
/// read whole but is itself a struct keeps the parts of it that read.
fn salvage(
    body: &str,
    wrap: &dyn Fn(&str) -> String,
    reads: &dyn Fn(&str) -> bool,
) -> Option<String> {
    let mut kept = Vec::new();
    for (name, value) in fields(body)? {
        let one = format!("({name}:{value})");
        if reads(&wrap(&one)) {
            kept.push(format!("{name}:{value}"));
        } else if value.starts_with('(') {
            let inner_wrap = |inner: &str| wrap(&format!("({name}:{inner})"));
            if let Some(inner) = salvage(value, &inner_wrap, reads) {
                kept.push(format!("{name}:{inner}"));
            }
        }
    }
    (!kept.is_empty()).then(|| format!("({})", kept.join(",")))
}

/// The `name:value` fields of a RON struct text `(name:value,...)`, or None
/// when the text is not one.
fn fields(body: &str) -> Option<Vec<(&str, &str)>> {
    let inner = body.strip_prefix('(')?.strip_suffix(')')?;
    let mut out = Vec::new();
    for part in split_top(inner) {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        let (name, value) = part.split_once(':')?;
        let name = name.trim();
        if name.is_empty() || !name.chars().all(|c| c.is_alphanumeric() || c == '_') {
            return None;
        }
        out.push((name, value.trim()));
    }
    Some(out)
}

/// `text` split at the commas outside brackets, strings and chars.
fn split_top(text: &str) -> Vec<&str> {
    let (mut parts, mut depth, mut start) = (Vec::new(), 0i32, 0);
    let mut quote: Option<char> = None;
    let mut escaped = false;
    for (i, c) in text.char_indices() {
        if let Some(q) = quote {
            if escaped {
                escaped = false;
            } else if c == '\\' {
                escaped = true;
            } else if c == q {
                quote = None;
            }
            continue;
        }
        match c {
            '"' | '\'' => quote = Some(c),
            '(' | '[' | '{' => depth += 1,
            ')' | ']' | '}' => depth -= 1,
            ',' if depth == 0 => {
                parts.push(&text[start..i]);
                start = i + 1;
            }
            _ => {}
        }
    }
    parts.push(&text[start..]);
    parts
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::Theme;
    use std::collections::HashMap;

    struct Mem(HashMap<String, String>);

    impl eframe::Storage for Mem {
        fn get_string(&self, key: &str) -> Option<String> {
            self.0.get(key).cloned()
        }
        fn set_string(&mut self, key: &str, value: String) {
            self.0.insert(key.to_owned(), value);
        }
        fn remove_string(&mut self, key: &str) {
            self.0.remove(key);
        }
        fn flush(&mut self) {}
    }

    fn saved() -> Settings {
        Settings {
            center: 390_087_995.0,
            gain_db: 42.0,
            theme: Theme::Light,
            ppm: 1.5,
            ..Settings::default()
        }
    }

    #[test]
    fn the_settings_of_the_old_key_are_read() {
        let text = ron::to_string(&saved()).unwrap();
        let st = Mem([(OLD_STORAGE_KEY.to_owned(), text)].into());
        let s = load(&st, crate::settings::STORAGE_KEY, OLD_STORAGE_KEY).unwrap();
        assert_eq!(s.center, 390_087_995.0);
        assert_eq!(s.theme, Theme::Light);
    }

    #[test]
    fn the_new_key_wins_over_the_old_one() {
        let mut new = saved();
        new.gain_db = 10.0;
        let st = Mem([
            (
                OLD_STORAGE_KEY.to_owned(),
                ron::to_string(&saved()).unwrap(),
            ),
            (
                crate::settings::STORAGE_KEY.to_owned(),
                ron::to_string(&new).unwrap(),
            ),
        ]
        .into());
        assert_eq!(
            load(&st, crate::settings::STORAGE_KEY, OLD_STORAGE_KEY)
                .unwrap()
                .gain_db,
            10.0
        );
    }

    #[test]
    fn one_unreadable_field_keeps_the_others() {
        let text = ron::to_string(&saved()).unwrap();
        // a theme this version does not know, and a type that changed
        let broken = text
            .replace("theme:Light", "theme:Purple")
            .replace("ppm:1.5", "ppm:\"x\"");
        assert!(ron::from_str::<Settings>(&broken).is_err());
        let s = parse(&broken).unwrap();
        assert_eq!((s.center, s.gain_db), (390_087_995.0, 42.0));
        assert_eq!((s.theme, s.ppm), (Theme::Dark, 0.0));
    }

    #[test]
    fn an_unreadable_part_of_a_group_keeps_the_rest_of_the_group() {
        let mut s = saved();
        s.source.rtl_port = 4321;
        s.source.file_path = "C:\\a, (b).sigmf-meta".to_owned();
        let text = ron::to_string(&s).unwrap();
        let broken = text.replace("kind:", "kind:NoSuchRadio,old_kind:");
        assert!(ron::from_str::<Settings>(&broken).is_err());
        let back = parse(&broken).unwrap();
        assert_eq!(back.source.rtl_port, 4321);
        assert_eq!(back.source.file_path, "C:\\a, (b).sigmf-meta");
        assert_eq!(back.gain_db, 42.0);
    }

    #[test]
    fn text_that_is_not_settings_gives_none() {
        assert!(parse("not settings").is_none());
        assert!(parse("").is_none());
    }
}
