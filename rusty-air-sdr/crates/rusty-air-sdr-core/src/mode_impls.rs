use super::*;

impl ModeId {
    /// The key text.
    pub fn as_str(self) -> &'static str {
        self.0
    }

    /// The id with this key, for text read at run time (a settings file, a
    /// command line). Each distinct key is leaked once and reused, so the
    /// memory is bounded: at most 4096 keys of at most 64 bytes.
    pub fn intern(key: &str) -> ModeId {
        use std::collections::HashSet;
        use std::sync::{LazyLock, Mutex};
        static TABLE: LazyLock<Mutex<HashSet<&'static str>>> =
            LazyLock::new(|| Mutex::new(HashSet::new()));
        let mut end = key.len().min(MAX_ID_LEN);
        while !key.is_char_boundary(end) {
            end -= 1;
        }
        let key = &key[..end];
        let mut t = TABLE.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(k) = t.get(key) {
            return ModeId(k);
        }
        if t.len() >= MAX_INTERNED {
            return ModeId("unknown");
        }
        let k: &'static str = Box::leak(key.to_owned().into_boxed_str());
        t.insert(k);
        ModeId(k)
    }
}

impl std::fmt::Display for ModeId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.pad(self.0)
    }
}

impl Serialize for ModeId {
    fn serialize<S: serde::Serializer>(&self, s: S) -> std::result::Result<S::Ok, S::Error> {
        s.serialize_str(self.0)
    }
}

impl<'de> Deserialize<'de> for ModeId {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> std::result::Result<Self, D::Error> {
        let s = std::borrow::Cow::<'de, str>::deserialize(d)?;
        Ok(ModeId::intern(&s))
    }
}

impl ModeInfo {
    /// The marker edges relative to the tuned frequency (low, high), Hz.
    pub fn band(&self) -> (Hz, Hz) {
        let half = self.bandwidth.abs() * 0.5;
        (self.band_center - half, self.band_center + half)
    }

    /// Step for click-to-tune: a power of ten near a tenth of the bandwidth.
    pub fn tuning_step(&self) -> Hz {
        let b = self.bandwidth.abs() / 10.0;
        if !b.is_finite() || b < 1.0 {
            return 1.0;
        }
        10f64.powi(b.log10().floor() as i32)
    }

    /// True when `query` (lower case words) matches the name, id, blurb, group
    /// or keys: every word must appear in one of them.
    pub fn matches(&self, query: &str) -> bool {
        // No word: every mode matches. The lists of modes ask this for
        // each mode in each frame, so the text below is not made for it.
        if query.trim().is_empty() {
            return true;
        }
        let hay = format!(
            "{} {} {} {} {}",
            self.name, self.id.0, self.blurb, self.group, self.keys
        )
        .to_lowercase();
        query
            .to_lowercase()
            .split_whitespace()
            .all(|w| hay.contains(w))
    }
}

impl Param {
    pub fn new(key: &str, label: &str, value: impl ToString, kind: ParamKind) -> Param {
        Param {
            key: key.to_owned(),
            label: label.to_owned(),
            value: value.to_string(),
            kind,
        }
    }

    pub fn bool(key: &str, label: &str, value: bool) -> Param {
        Param::new(key, label, value, ParamKind::Bool)
    }

    pub fn int(key: &str, label: &str, value: i64, min: i64, max: i64) -> Param {
        Param::new(key, label, value, ParamKind::Int { min, max })
    }

    pub fn float(key: &str, label: &str, value: f64, min: f64, max: f64) -> Param {
        Param::new(key, label, value, ParamKind::Float { min, max })
    }

    pub fn choice(key: &str, label: &str, value: &str, options: &[&str]) -> Param {
        let options = options.iter().map(|s| (*s).to_owned()).collect();
        Param::new(key, label, value, ParamKind::Choice(options))
    }

    pub fn text(key: &str, label: &str, value: &str) -> Param {
        Param::new(key, label, value, ParamKind::Text)
    }
}

impl ParamKind {
    /// Check a value; an error says why it is refused.
    pub fn check(&self, value: &str) -> Result<()> {
        let bad = |why: &str| Err(Error::Format(format!("\"{value}\": {why}")));
        match self {
            ParamKind::Bool if value == "true" || value == "false" => Ok(()),
            ParamKind::Bool => bad("not true or false"),
            ParamKind::Int { min, max } => match value.trim().parse::<i64>() {
                Ok(v) if (*min..=*max).contains(&v) => Ok(()),
                Ok(_) => bad(&format!("not in {min}..={max}")),
                Err(_) => bad("not a whole number"),
            },
            ParamKind::Float { min, max } => match value.trim().parse::<f64>() {
                Ok(v) if v.is_finite() && v >= *min && v <= *max => Ok(()),
                Ok(_) => bad(&format!("not in {min}..={max}")),
                Err(_) => bad("not a number"),
            },
            ParamKind::Choice(c) if c.iter().any(|o| o == value) => Ok(()),
            ParamKind::Choice(_) => bad("not one of the choices"),
            ParamKind::Text => Ok(()),
        }
    }
}

impl Decode {
    pub fn new(mode: ModeId, summary: impl Into<String>) -> Self {
        Decode {
            mode,
            time: now(),
            summary: summary.into(),
            fields: Vec::new(),
            position: None,
        }
    }

    pub fn field(mut self, k: impl Into<String>, v: impl ToString) -> Self {
        self.fields.push((k.into(), v.to_string()));
        self
    }

    pub fn at(mut self, lat: f64, lon: f64) -> Self {
        if lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0 {
            self.position = Some((lat, lon));
        }
        self
    }
}

/// The time of a decode. A receiver that is built into a plugin (WebAssembly without a
/// system interface, `docs/PLUGINS.md`) has no clock: `SystemTime::now` panics there. The
/// program sets the time when it takes the decode from the plugin.
fn now() -> SystemTime {
    #[cfg(all(target_arch = "wasm32", target_os = "unknown"))]
    return SystemTime::UNIX_EPOCH;
    #[cfg(not(all(target_arch = "wasm32", target_os = "unknown")))]
    SystemTime::now()
}

impl Station {
    /// Set the position; refuse (None) a position out of range or NaN.
    pub fn at(mut self, lat: f64, lon: f64) -> Self {
        self.position =
            (lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0)
                .then_some((lat, lon));
        self
    }

    /// The 6-character Maidenhead locator of the position ("KO24pq").
    pub fn locator(&self) -> Option<String> {
        let (lat, lon) = self.position?;
        let lon = (lon + 180.0).clamp(0.0, 359.999_999);
        let lat = (lat + 90.0).clamp(0.0, 179.999_999);
        let f = |v: f64, base: u8| char::from(base + v as u8);
        let mut s = String::with_capacity(6);
        s.push(f(lon / 20.0, b'A'));
        s.push(f(lat / 10.0, b'A'));
        s.push(f((lon % 20.0) / 2.0, b'0'));
        s.push(f(lat % 10.0, b'0'));
        s.push(f((lon % 2.0) * 12.0, b'a'));
        s.push(f((lat % 1.0) * 24.0, b'a'));
        Some(s)
    }
}

impl std::fmt::Debug for ImageOut {
    /// Without the pixels (they would fill a log).
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ImageOut")
            .field("key", &self.key)
            .field("title", &self.title)
            .field("width", &self.width)
            .field("height", &self.height)
            .field("rgba_bytes", &self.rgba.len())
            .field("partial", &self.partial)
            .finish()
    }
}

impl ImageOut {
    /// True when `rgba` holds exactly `width * height` pixels (and is not empty).
    pub fn is_valid(&self) -> bool {
        let n = u64::from(self.width) * u64::from(self.height) * 4;
        n > 0 && self.rgba.len() as u64 == n
    }
}

impl RxOutput {
    pub fn clear(&mut self) {
        self.decodes.clear();
        self.audio = None;
        self.images.clear();
        self.text.clear();
        self.tables.clear();
        self.retune = None;
    }

    /// True when the block gave nothing.
    pub fn is_empty(&self) -> bool {
        self.decodes.is_empty()
            && self.audio.is_none()
            && self.images.is_empty()
            && self.text.is_empty()
            && self.tables.is_empty()
            && self.retune.is_none()
    }
}
