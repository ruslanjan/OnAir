# rusty-air-sdr-store

The results store of RustyAirSDR: the decode history and the sessions on disk, memories and frequency lists, band plans, presets, exports,
backup and restore, and offline data packs.

Platform package `store` (number 1): see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md). The panels are in
`crates/rusty-air-sdr-app/src/panels/store.rs`: History, Sessions, Memories, Band plans, Presets, Backup and Data packs.

## What it does

| Module | What | C++ source |
|---|---|---|
| `history` | Decode history: one JSON lines file per UTC day (`history/YYYY-MM-DD.jsonl`) and an index (`history/index.json`). Queries (time span, mode, session, text, only with a position, newest or oldest first, pages) read only the day files that can hold a match. Retention by age and by size. | `session/session_store.cpp`, `session/retention.cpp`, `results/` |
| `session` | Sessions (one listening run): `sessions.jsonl`, one session per line, later lines replace earlier ones, compaction, orphan sessions closed at the next open. | `session/session_db.cpp`, `session/session_id.cpp` |
| `store` | The store thread. `HistoryStore::feed` gives a `StoreFeed` for the engine tap: the engine thread only copies a decode into a bounded queue (a full queue drops and counts). The thread writes in batches, runs the retention and applies edits. Queries run on their own thread. | `results/engine_results.cpp` |
| `memory` | Memories (frequency, mode, receiver settings, bank, group, tags). Reads and writes the C++ `memories.json` and memory CSV files. | `channels/memory_bank.cpp`, `memory_io.cpp`, `memory_json.cpp`, `channel.cpp`, `channel_db.cpp` |
| `listfmt` | Lists of other programs (SDR++ Frequency Manager JSON, SDR# `frequencies.xml`, CHIRP CSV, plain CSV), the import preview with merge rules, "My lists" and the built-in lists. | `channels/memory_formats.cpp` |
| `freqdb` | The built-in frequency database (`data/frequencies/*.tsv`, compiled in). | `channels/freq_db.cpp` |
| `bandplan` | Band plans of countries (`data/bandplans.json`, compiled in), user plans from CSV or JSON, validation, the registry. | `bandplan/bandplan.cpp` |
| `preset` | Presets: the `.onairpreset` file and the `presets.json` store. Unknown fields are kept. Secrets are never read or written. The location is left out of an export unless the user asks for it. | `presets/preset.cpp` |
| `export` | Pure writers: CSV, JSON, plain text, KML, GPX, GeoJSON. Bad coordinates are left out (never 0,0). | `export/exporters.cpp` |
| `backup` | Backup and restore (`.onairbackup`, a stored zip with `manifest.txt`). The reader refuses compression, encryption, zip64, unsafe names, bad CRCs and overlapping entries. A restore never writes code. Automatic backups with a count limit. | `backup/backup.cpp` |
| `packs` | Offline data packs: the catalog, fetch through a `Fetcher`, SHA-256 check, resume, re-check, delete. Network addresses are refused until the user turns the setting on (off by default). This crate has no network code. | `packs/packs.cpp`, `packs/datasets.cpp` |
| `util` | UTC dates without a time crate, atomic file writes, the CSV reader and writer. | - |

The data folder is `RUSTYAIRSDR_DATA_DIR` when it is set (Android sets it), else `RustyAirSDR/Data` in the user's home folder,
beside `RustyAirSDR/Recordings`. Older versions used the system data folder (`~/.local/share/rustyairsdr` on Linux,
`%APPDATA%\RustyAirSDR\data` on Windows); `default_root` moves it to the new place once (it stays where it is when the
move fails). It is never the folder of OnAir SDR, so both programs can run side by side.

## Tests

`cargo test -p rusty-air-sdr-store` (50 tests, no hardware, no network):

* write and read back 100 000 decodes, query pages and filters;
* a damaged day file (a bad line, a line cut short) and a wrong index;
* retention by age and by size; delete the decodes of a session;
* the tap feed: sessions open and close, decodes go to the right session; a full queue drops and counts;
* sessions: put, edit, delete, reload, compaction;
* memories: JSON and CSV round trips, the C++ `memories.json` and CSV files, damaged JSON, recall order;
* list formats: SDR++, SDR#, CHIRP, plain CSV, format detection, import preview and merge;
* the built-in frequency data and band plans parse and pass validation; band plan validation messages and CSV units;
* presets: validation, file round trip with unknown fields, no location in an export, apply against a radio;
* exports: KML, GPX and GeoJSON known answers, CSV and text tables;
* backup: zip round trip and CRC, refusals, paths, create and restore, manifest versions, automatic backups;
* packs: SHA-256 known answer, catalog, fetch, check, resume and remove with a local fetcher.

`cargo clippy -p rusty-air-sdr-store --all-targets -- -D warnings` is clean.

## Dependencies

All are MIT or Apache-2.0: `serde`, `serde_json`, `crossbeam-channel`, `directories`, `log`, `sha2`, `crc32fast`. No database: plain
JSON lines files and an index are enough.

## Not ported

* `msgdb` (the SQLite FTS5 message database with throttling per object): the history text search replaces it for now.
* `session/privacy.cpp`, `session/record_rules.cpp` (recording rules), `session/track_book.cpp` (tracks; the `geo` package may read
  positions from the history).
* `channels/tvplan.cpp` (TV channel rasters) and `channels/channel_find.cpp`.
* `export/mode_exports.cpp` (exports special to one mode) and `sessionmodes/` (mode adapters for sessions).
* `results/rx_json.cpp`, `results/web_*` (JSON for the web server: package `net`).
* `pstore/` (the plugin store and marketplace client: it needs network code and signature keys).
* The encrypted secrets in a backup, and the HTTPS fetcher for the data packs (the program must give a `Fetcher`).
