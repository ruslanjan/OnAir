// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Check for updates": asks GitHub for the releases of this fork and says
//! whether one is newer than the running program. It goes to the network
//! only when the user presses the button, never by itself.
//!
//! The release number comes from the tag that the release workflow builds
//! (`RUSTYAIRSDR_RELEASE_TAG`, for example `v0.2.26`). A build without it (a
//! local `cargo build`) is a development build: it shows the newest release
//! and a link, and does not claim to be older or newer.

use std::sync::{Arc, Mutex};
use std::time::Duration;

/// The releases of this fork, newest first (GitHub REST API).
const API_URL: &str = "https://api.github.com/repos/ruslanjan/RustyAirSDR/releases?per_page=20";

/// The tag this program was built from, when a release run built it.
pub const RELEASE_TAG: Option<&str> = option_env!("RUSTYAIRSDR_RELEASE_TAG");

/// The version to show: the release tag without its `v`, or the crate
/// version with "-dev" for a build that is not a release.
pub fn running_version() -> String {
    match RELEASE_TAG.and_then(parse_version) {
        Some(_) => RELEASE_TAG
            .unwrap_or_default()
            .trim_start_matches(['v', 'V'])
            .to_owned(),
        None => format!("{}-dev", env!("CARGO_PKG_VERSION")),
    }
}

/// `v0.2.26` / `0.2.26` / `v1.2` as numbers; any suffix after `-` or `+` is ignored.
pub fn parse_version(tag: &str) -> Option<Vec<u64>> {
    let t = tag.trim().trim_start_matches(['v', 'V']);
    let core = t.split(['-', '+']).next()?;
    let v: Option<Vec<u64>> = core.split('.').map(|p| p.parse().ok()).collect();
    v.filter(|v| !v.is_empty())
}

/// `a` is newer than `b` (missing parts count as 0: 0.3 == 0.3.0).
fn newer(a: &[u64], b: &[u64]) -> bool {
    let n = a.len().max(b.len());
    let at = |v: &[u64], i: usize| v.get(i).copied().unwrap_or(0);
    (0..n)
        .map(|i| (at(a, i), at(b, i)))
        .find(|(x, y)| x != y)
        .is_some_and(|(x, y)| x > y)
}

/// One release on GitHub.
#[derive(Clone, Debug, PartialEq)]
pub struct Release {
    pub tag: String,
    pub url: String,
    pub prerelease: bool,
}

/// The newest release with files in the answer of [`API_URL`]. Drafts, tags
/// that are not version numbers and releases whose files are not uploaded
/// yet (the release run is still building) are skipped.
pub fn newest_release(json: &str) -> Result<Option<Release>, String> {
    let list: serde_json::Value =
        serde_json::from_str(json).map_err(|e| format!("unreadable answer: {e}"))?;
    let list = list
        .as_array()
        .ok_or("the answer is not a list of releases")?;
    let mut best: Option<(Vec<u64>, Release)> = None;
    for r in list {
        let tag = r["tag_name"].as_str().unwrap_or_default();
        let Some(v) = parse_version(tag) else {
            continue;
        };
        if r["draft"].as_bool().unwrap_or(false)
            || r["assets"].as_array().is_none_or(|a| a.is_empty())
        {
            continue;
        }
        if best.as_ref().is_some_and(|(b, _)| !newer(&v, b)) {
            continue;
        }
        let url = r["html_url"]
            .as_str()
            .map(str::to_owned)
            .unwrap_or_else(|| format!("{}/tag/{tag}", rusty_air_sdr_core::RELEASES_URL));
        best = Some((
            v,
            Release {
                tag: tag.to_owned(),
                url,
                prerelease: r["prerelease"].as_bool().unwrap_or(false),
            },
        ));
    }
    Ok(best.map(|(_, r)| r))
}

/// What the last check found.
#[derive(Clone, Debug, PartialEq)]
pub enum Status {
    Idle,
    Checking,
    /// This release is the newest (or newer than any published one).
    UpToDate(String),
    Available(Release),
    /// A development build: the newest release, for comparison.
    DevBuild(Release),
    /// No published release has files yet.
    NoRelease,
    Failed(String),
}

/// What the check finds for the running tag `running` and the newest release.
pub fn verdict(running: Option<&str>, newest: Option<Release>) -> Status {
    let Some(newest) = newest else {
        return Status::NoRelease;
    };
    match running.and_then(parse_version) {
        None => Status::DevBuild(newest),
        Some(cur) => match parse_version(&newest.tag) {
            Some(nv) if newer(&nv, &cur) => Status::Available(newest),
            _ => Status::UpToDate(running.unwrap_or_default().to_owned()),
        },
    }
}

/// The button's state; the check runs on its own thread.
#[derive(Clone)]
pub struct UpdateCheck {
    status: Arc<Mutex<Status>>,
}

impl Default for UpdateCheck {
    fn default() -> Self {
        UpdateCheck {
            status: Arc::new(Mutex::new(Status::Idle)),
        }
    }
}

impl UpdateCheck {
    pub fn status(&self) -> Status {
        self.status
            .lock()
            .map(|s| s.clone())
            .unwrap_or(Status::Idle)
    }

    /// Starts a check, unless one is running.
    pub fn start(&self, ctx: &egui::Context) {
        {
            let Ok(mut s) = self.status.lock() else {
                return;
            };
            if *s == Status::Checking {
                return;
            }
            *s = Status::Checking;
        }
        let status = self.status.clone();
        let ctx = ctx.clone();
        let spawned = std::thread::Builder::new()
            .name("update-check".into())
            .spawn(move || {
                let found = fetch()
                    .and_then(|json| newest_release(&json))
                    .map(|n| verdict(RELEASE_TAG, n));
                let found = found.unwrap_or_else(Status::Failed);
                if let Ok(mut s) = status.lock() {
                    *s = found;
                }
                ctx.request_repaint();
            });
        if let Err(e) = spawned
            && let Ok(mut s) = self.status.lock()
        {
            *s = Status::Failed(e.to_string());
        }
    }

    /// The button in the menu bar. Pressing it checks; once a newer release
    /// is found, pressing it opens the release page.
    pub fn button(&self, ui: &mut egui::Ui) {
        let st = self.status();
        let (text, tip) = match &st {
            Status::Idle => (
                "Check for updates".to_owned(),
                format!(
                    "Ask GitHub whether a newer release than {} is out",
                    running_version()
                ),
            ),
            Status::Checking => (
                "Checking for updates…".to_owned(),
                "Asking GitHub for the releases".to_owned(),
            ),
            Status::UpToDate(t) => (
                "Up to date".to_owned(),
                format!("{t} is the newest release. Click to check again."),
            ),
            Status::Available(r) => (
                format!("Update available: {}", r.tag),
                format!(
                    "You run {}; {}{} is out. Click to open its download page.",
                    running_version(),
                    r.tag,
                    if r.prerelease { " (pre-release)" } else { "" }
                ),
            ),
            Status::DevBuild(r) => (
                format!("Latest release: {}", r.tag),
                format!(
                    "This is a development build ({}), not a release. Click to open the download page of {}.",
                    running_version(),
                    r.tag
                ),
            ),
            Status::NoRelease => (
                "No release yet".to_owned(),
                "GitHub has no release with files yet. Click to check again.".to_owned(),
            ),
            Status::Failed(e) => (
                "Update check failed".to_owned(),
                format!("{e}. Click to try again."),
            ),
        };
        let mut rich = egui::RichText::new(text);
        if matches!(st, Status::Available(_)) {
            rich = rich.strong().color(ui.visuals().warn_fg_color);
        }
        let b = ui
            .add_enabled(st != Status::Checking, egui::Button::new(rich).small())
            .on_hover_text(tip);
        if b.clicked() {
            match st {
                Status::Available(r) | Status::DevBuild(r) => {
                    ui.ctx().open_url(egui::OpenUrl::new_tab(r.url))
                }
                _ => self.start(ui.ctx()),
            }
        }
    }
}

/// Reads the release list from GitHub.
// ring's provider is marked deprecated only for the post-quantum key
// exchange; it is the provider without C build tools (as in rusty-air-sdr-geo).
#[allow(deprecated)]
fn fetch() -> Result<String, String> {
    use ureq::tls::{TlsConfig, TlsProvider};
    let tls = TlsConfig::builder()
        .provider(TlsProvider::Rustls)
        .unversioned_rustls_crypto_provider(Arc::new(rustls::crypto::ring::default_provider()))
        .build();
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .tls_config(tls)
        .timeout_global(Some(Duration::from_secs(20)))
        .https_only(true)
        .user_agent(concat!("RustyAirSDR/", env!("CARGO_PKG_VERSION")))
        .http_status_as_error(false)
        .build()
        .new_agent();
    let resp = agent
        .get(API_URL)
        .header("Accept", "application/vnd.github+json")
        .call()
        .map_err(|e| format!("no answer from GitHub: {e}"))?;
    let st = resp.status().as_u16();
    if st != 200 {
        return Err(if st == 403 || st == 429 {
            format!("GitHub refused (HTTP {st}, too many checks; try later)")
        } else {
            format!("GitHub answered HTTP {st}")
        });
    }
    resp.into_body()
        .with_config()
        .limit(4 << 20)
        .read_to_string()
        .map_err(|e| format!("the answer broke off: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIST: &str = r#"[
        {"tag_name":"v0.2.27","prerelease":true,"draft":false,"html_url":"https://x/v0.2.27","assets":[]},
        {"tag_name":"v0.2.26","prerelease":false,"draft":false,"html_url":"https://x/v0.2.26","assets":[{"name":"a"}]},
        {"tag_name":"v0.2.3","prerelease":false,"draft":false,"html_url":"https://x/v0.2.3","assets":[{"name":"a"}]},
        {"tag_name":"v9.9.9","prerelease":false,"draft":true,"html_url":"https://x/v9","assets":[{"name":"a"}]},
        {"tag_name":"nightly","prerelease":false,"draft":false,"html_url":"https://x/n","assets":[{"name":"a"}]}
    ]"#;

    #[test]
    fn versions_compare_as_numbers() {
        assert_eq!(parse_version("v0.2.26"), Some(vec![0, 2, 26]));
        assert_eq!(parse_version("V1.0-rc1"), Some(vec![1, 0]));
        assert_eq!(parse_version("nightly"), None);
        assert!(newer(&[0, 2, 26], &[0, 2, 3]));
        assert!(!newer(&[0, 3], &[0, 3, 0]));
        assert!(newer(&[1], &[0, 99, 99]));
    }

    #[test]
    fn the_newest_release_with_files_is_found() {
        let r = newest_release(LIST).unwrap().unwrap();
        assert_eq!(r.tag, "v0.2.26");
        assert_eq!(r.url, "https://x/v0.2.26");
        assert_eq!(newest_release("[]").unwrap(), None);
        assert!(newest_release("{\"message\":\"x\"}").is_err());
    }

    #[test]
    fn the_verdict_compares_with_the_running_tag() {
        let n = newest_release(LIST).unwrap();
        assert!(
            matches!(verdict(Some("v0.2.24"), n.clone()), Status::Available(r) if r.tag == "v0.2.26")
        );
        assert_eq!(
            verdict(Some("v0.2.26"), n.clone()),
            Status::UpToDate("v0.2.26".into())
        );
        assert_eq!(
            verdict(Some("v0.2.27"), n.clone()),
            Status::UpToDate("v0.2.27".into())
        );
        assert!(matches!(verdict(None, n), Status::DevBuild(_)));
        assert_eq!(verdict(Some("v0.2.26"), None), Status::NoRelease);
    }

    /// Goes to GitHub: `cargo test -p rusty-air-sdr-app --lib live_release_list -- --ignored`.
    #[test]
    #[ignore = "network"]
    fn live_release_list() {
        let r = newest_release(&fetch().unwrap())
            .unwrap()
            .expect("a release with files");
        assert!(parse_version(&r.tag).is_some(), "{r:?}");
        eprintln!("{r:?}");
    }
}
