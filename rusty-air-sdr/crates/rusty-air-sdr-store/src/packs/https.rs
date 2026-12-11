// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The HTTPS fetcher of the data packs (feature `https`): `https://`
//! addresses with ureq and rustls (ring provider, Mozilla roots from
//! webpki-roots), `file://` addresses through [`FileFetcher`]. The
//! transfer streams into the file, stops at `max_bytes`, and looks at the
//! cancel flag between the reads. It goes only to the addresses of the
//! catalog (the pack sources, never a RustyAirSDR server), and only after the
//! user allowed downloads ([`PackManager::set_allow_network`]).

use super::*;
use std::io::Write;
use std::time::Duration;

/// The time limit of one connection and of each read.
const TIMEOUT: Duration = Duration::from_secs(30);
/// Most redirects followed (a pack source can move a file).
const MAX_REDIRECTS: u32 = 5;

/// See the module text.
pub struct HttpsFetcher {
    agent: ureq::Agent,
    /// Tests only: `http://127.0.0.1` is permitted too.
    plain_loopback: bool,
}

impl Default for HttpsFetcher {
    fn default() -> Self {
        HttpsFetcher::new()
    }
}

impl HttpsFetcher {
    // ring's provider is marked deprecated only for the post-quantum key
    // exchange; it is the provider without C build tools (as in rusty-air-sdr-geo).
    #[allow(deprecated)]
    pub fn new() -> HttpsFetcher {
        use ureq::tls::{TlsConfig, TlsProvider};
        let tls = TlsConfig::builder()
            .provider(TlsProvider::Rustls)
            .unversioned_rustls_crypto_provider(Arc::new(rustls::crypto::ring::default_provider()))
            .build();
        let agent = ureq::Agent::config_builder()
            .tls_config(tls)
            .timeout_connect(Some(TIMEOUT))
            .timeout_recv_response(Some(TIMEOUT))
            .timeout_recv_body(Some(Duration::from_secs(600)))
            .max_redirects(MAX_REDIRECTS)
            .https_only(true)
            .user_agent(concat!("data-packs/", env!("CARGO_PKG_VERSION")))
            .http_status_as_error(false)
            .build()
            .new_agent();
        HttpsFetcher { agent, plain_loopback: false }
    }

    /// A fetcher that also takes `http://127.0.0.1:<port>/` (the tests
    /// serve files from a local socket).
    #[cfg(test)]
    pub(crate) fn with_plain_loopback() -> HttpsFetcher {
        let agent = ureq::Agent::config_builder()
            .timeout_global(Some(Duration::from_secs(10)))
            .http_status_as_error(false)
            .build()
            .new_agent();
        HttpsFetcher { agent, plain_loopback: true }
    }

    fn allowed(&self, url: &str) -> bool {
        url.starts_with("https://") || (self.plain_loopback && url.starts_with("http://127.0.0.1:"))
    }
}

impl Fetcher for HttpsFetcher {
    fn fetch(
        &self,
        url: &str,
        out: &Path,
        max_bytes: u64,
        cancel: &AtomicBool,
        tick: &dyn Fn(u64),
    ) -> Result<(), FetchError> {
        if url.starts_with("file://") {
            return FileFetcher.fetch(url, out, max_bytes, cancel, tick);
        }
        if !self.allowed(url) {
            return Err(FetchError::Refused(format!("only https:// and file:// addresses: {url}")));
        }
        if cancel.load(Ordering::Relaxed) {
            return Err(FetchError::Cancelled);
        }
        let resp = self.agent.get(url).call().map_err(|e| FetchError::Failed(e.to_string()))?;
        let st = resp.status().as_u16();
        match st {
            200 => {}
            404 | 410 | 401 | 403 => return Err(FetchError::Refused(format!("HTTP {st}"))),
            _ => return Err(FetchError::Failed(format!("HTTP {st}"))),
        }
        let mut src = resp.into_body().into_reader();
        let mut dst = std::fs::File::create(out).map_err(|e| FetchError::Failed(e.to_string()))?;
        let mut buf = vec![0u8; 1 << 16];
        let mut n: u64 = 0;
        loop {
            if cancel.load(Ordering::Relaxed) {
                return Err(FetchError::Cancelled);
            }
            let k = src.read(&mut buf).map_err(|e| FetchError::Failed(e.to_string()))?;
            if k == 0 {
                dst.flush().map_err(|e| FetchError::Failed(e.to_string()))?;
                return Ok(());
            }
            n += k as u64;
            if n > max_bytes {
                return Err(FetchError::Failed("the file is larger than expected".into()));
            }
            dst.write_all(&buf[..k]).map_err(|e| FetchError::Failed(e.to_string()))?;
            tick(n);
        }
    }
}

/// The fetcher of a new [`PackManager`]: HTTPS and files.
pub(super) fn default_fetcher() -> Arc<dyn Fetcher> {
    Arc::new(HttpsFetcher::new())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::TempDir;
    use std::io::{BufRead, BufReader};
    use std::net::TcpListener;

    /// Serves `body` with `status` to each connection, `n` times.
    fn serve(status: &'static str, body: Vec<u8>, n: usize) -> String {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        std::thread::spawn(move || {
            for s in l.incoming().take(n) {
                let Ok(mut s) = s else { continue };
                let mut r = BufReader::new(s.try_clone().unwrap());
                let mut line = String::new();
                while r.read_line(&mut line).is_ok_and(|k| k > 2) {
                    line.clear();
                }
                let head = format!("HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n", body.len());
                let _ = s.write_all(head.as_bytes());
                let _ = s.write_all(&body);
            }
        });
        format!("http://127.0.0.1:{port}/pack.txt")
    }

    #[test]
    fn fetches_into_the_file_with_progress() {
        let d = TempDir::new("https-ok");
        let out = d.path().join("x.txt");
        let url = serve("200 OK", b"hello pack".to_vec(), 1);
        let seen = std::sync::atomic::AtomicU64::new(0);
        let f = HttpsFetcher::with_plain_loopback();
        f.fetch(&url, &out, 1000, &AtomicBool::new(false), &|n| seen.store(n, Ordering::Relaxed)).unwrap();
        assert_eq!(std::fs::read(&out).unwrap(), b"hello pack");
        assert_eq!(seen.load(Ordering::Relaxed), 10);
    }

    #[test]
    fn refuses_missing_files_large_files_and_plain_http() {
        let d = TempDir::new("https-bad");
        let out = d.path().join("x.txt");
        let f = HttpsFetcher::with_plain_loopback();
        let no = AtomicBool::new(false);
        let url = serve("404 Not Found", b"no".to_vec(), 1);
        assert!(matches!(f.fetch(&url, &out, 1000, &no, &|_| {}), Err(FetchError::Refused(_))));
        let url = serve("200 OK", vec![7u8; 5000], 1);
        assert!(matches!(f.fetch(&url, &out, 100, &no, &|_| {}), Err(FetchError::Failed(_))));
        let url = serve("200 OK", b"x".to_vec(), 1);
        assert_eq!(f.fetch(&url, &out, 10, &AtomicBool::new(true), &|_| {}), Err(FetchError::Cancelled));
        // the normal fetcher takes https:// and file:// only
        let strict = HttpsFetcher::new();
        assert!(matches!(strict.fetch("http://example.org/a", &out, 10, &no, &|_| {}), Err(FetchError::Refused(_))));
        assert!(matches!(strict.fetch("ftp://example.org/a", &out, 10, &no, &|_| {}), Err(FetchError::Refused(_))));
        let src = d.path().join("src.txt");
        std::fs::write(&src, b"local").unwrap();
        strict.fetch(&format!("file://{}", src.display()), &out, 10, &no, &|_| {}).unwrap();
        assert_eq!(std::fs::read(&out).unwrap(), b"local");
    }

    #[test]
    fn a_new_manager_takes_https_but_only_when_allowed() {
        let data = TempDir::new("https-m-data");
        let cache = TempDir::new("https-m-cache");
        let mut m = PackManager::new(data.path(), cache.path());
        let p = builtin_catalog().into_iter().find(|p| p.files.iter().all(|f| f.url.starts_with("https://"))).unwrap();
        let e = m.start(&p.id).unwrap_err();
        assert!(e.contains("off"), "{e}");
        m.set_fetcher(Arc::new(HttpsFetcher::with_plain_loopback()));
        m.set_allow_network(true);
        let url = serve("200 OK", b"line 1\n".to_vec(), 1);
        m.set_catalog(vec![Pack {
            id: "t".into(),
            files: vec![PackFile { url, rel: "t/a.txt".into(), ..Default::default() }],
            ..Default::default()
        }]);
        m.start("t").unwrap();
        m.join();
        assert_eq!(m.state(), State::Done, "{}", m.error());
        assert_eq!(std::fs::read(data.path().join("t/a.txt")).unwrap(), b"line 1\n");
    }
}
