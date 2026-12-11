# Features that use the OnAir servers: not ported

The Rust port does not port the C++ features that send data to, or get data from, the OnAir project servers (`*.on-air.dev`).
This is a decision of the project owner. The Rust port works fully without these servers. The attribution line and the
credit for the OnAir contributors in the About screen stay, because the licence requires them (ADDITIONAL-TERMS.md).

| C++ feature | C++ source | Server | Status in the Rust port |
|---|---|---|---|
| Crash reports (send a report after a crash) | `core/src/engine/crash_report.cpp` | OnAir crash endpoint | Not ported. The Rust app writes local log files instead (`%LOCALAPPDATA%\RustyAirSDR\logs` on Windows), and a panic goes into the log. |
| Update check and the "update" notice | `app/` update notice, `core/src/engine/engine_loops.cpp` | `on-air.dev` | Not ported. |
| Live map share, map account and sign-in, reports, leaderboard | `app/badges/`, `app/ui/settings_table.h` (map settings) | `map.on-air.dev` (`/ingest`, `/api/...`, `/auth/callback`) | Not ported. The local map panel (`rusty-air-sdr-geo`) shows decodes on this computer only. |
| Map badges | `core/src/badges/badges_client.cpp`, `app/badges/` | `map.on-air.dev` | Not ported (the first Rust port of the badge logic was removed). |
| OnAir Web: web share, web directory, heartbeat | `app/webshare/`, `server/web/web_directory*.cpp` | `web.on-air.dev` | Not ported. The local remote API and web page of `rustyairsdr-server` (`rusty-air-sdr-remote`) stay; they listen on this computer or the LAN only. |
| Relay for remote access | `app/webshare/webshare.cpp`, `server/web/web_relay.h` | `relay.on-air.dev` | Not ported. |
| Rooms (shared listening rooms) | `app/rooms/` | `rooms.on-air.dev` | Not ported. |
| Plug-in marketplace and store | `core/src/pstore/`, `app/pstore/` | `plugins.on-air.dev` | Not ported. Plugins (`docs/PLUGINS.md`), the external program mode (`modes/plugins`) and codec plug-ins work from local files only. The Plugins window (Tools > Plugins) installs from a local folder. |
| Bug reports to the upstream project | upstream README, `CONTRIBUTING.md`, `docs/TROUBLESHOOTING.md` | `github.com/adswill/OnAir/issues`, Discord | Replaced. Bug reports go to https://github.com/ruslanjan/RustyAirSDR/issues (`rusty_air_sdr_core::ISSUES_URL`). The app has a "Report a bug" link next to "Copy diagnostics" and in the About screen. |
| Releases and release scripts | `tools/release/*.sh`, `.github/workflows/*.yml`, `packaging/` | `github.com/adswill/OnAir/releases`, `mirror.on-air.dev` | Replaced. The scripts use `ruslanjan/RustyAirSDR` (`rusty_air_sdr_core::RELEASES_URL`). The check of the C++ update feed and the mirror links were removed from `tools/release/check_versions.sh`. |
| Signal sample library | upstream README | `files.on-air.dev` | Not ported. No link. |
| Donations (Ko-fi) | `.github/FUNDING.yml` | `ko-fi.com/adswill` | Removed (`FUNDING.yml` deleted). |
| Map tile User-Agent | `rusty-air-sdr-geo` | `+https://on-air.dev` in the User-Agent | Replaced. The User-Agent is `RustyAirSDR/<version> (+https://github.com/ruslanjan/RustyAirSDR)`. |
| "Server and support" step of the first-run tour | `app/ui/tour_logic.h` | public map server, donations | Not ported. The tours of the Rust app (`rusty-air-sdr-app`, `src/tour/mod.rs`) have no such step, because the app has no server share and no donation link. |
| Download mirror | `app/app.h` | `mirror.on-air.dev` | Not ported. Data packs (`rusty-air-sdr-store`) use the original sources (CelesTrak, OurAirports), only when the user turns downloads on. |
| Transcripts shared to the map | `app/transcribe/transcribe_app.cpp` (`voiceForTrack`), `app/map/map_send.cpp` | Airband transcripts of an aircraft go to the OnAir map server as "VOICE" messages | Not ported. Transcripts and captions stay on the computer (`~/RustyAirSDR/transcripts`). |
| Android app: update check and "share the crash log" | `android/app/src/main/java/io/github/adswill/onair/` (update logic, `diag/CrashLog`) | `github.com/adswill/OnAir/releases`, the share sheet | Not ported. The Android app of the fork (`docs/ANDROID.md`) has no update check and sends nothing. New versions are on https://github.com/ruslanjan/RustyAirSDR/releases. The log is in the app's storage and in `logcat`. |
| DAB transmitter lists (TII) of the data packs | `rusty-air-sdr-store`, `packs/catalog.rs` (C++: `app/scan/scan_db_ui.cpp`) | `raw.githubusercontent.com/adswill/OnAir-channels/main/dab-tii/<CC>.csv` | Replaced. The lists download from this fork's copy, `raw.githubusercontent.com/ruslanjan/OnAir-channels/main/dab-tii/<CC>.csv` (a fork of `adswill/OnAir-channels`, CC0; `cities/` and `countries.csv` are GeoNames data, CC BY 4.0). The download starts only when the user pushes the button. The credits still name the original repository. |

## Kept on purpose

- `https://on-air.dev` in the attribution line and in the `// Based on OnAir ...` notices of the source files: the licence requires it.
- `https://github.com/adswill/OnAir/blob/main/CONTRIBUTORS.md` in the contributors credit: the licence requires it.
- Links to upstream issues in `CONTRIBUTORS.md` and `tools/gen_credits.py`: they credit the work of the original contributors.
- The speech models of the Transcripts window download from `huggingface.co/ggerganov/whisper.cpp` (as in the C++ app).
  This is the model repository of whisper.cpp, not an OnAir server. The download starts only when the user pushes Download
  and accepts the question; it asks for that one file, and the file is checked against a fixed SHA-256.

## Upstream server code in this repository

The C++ code of upstream stays in this repository in `legacy/` as the reference for the port, with its links and server URLs
unchanged (`legacy/app/`, `legacy/core/`, `legacy/server/`, `legacy/android/`, `legacy/relay/`, `legacy/web/`). The code that
runs the upstream servers is also there (`legacy/tools/marketplace/server`, `legacy/tools/web/site`, the map and relay workers).
The C++ paths in the table above are also under `legacy/`. The Rust port does not use any of it.
Do not deploy it under the upstream domains.

If one of these features is wanted later, add it as a separate crate that is off by default, and update this table.
