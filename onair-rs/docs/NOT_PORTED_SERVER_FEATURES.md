# Features that use the OnAir servers: not ported

The Rust port does not port the C++ features that send data to, or get data from, the OnAir project servers (`*.on-air.dev`).
This is a decision of the project owner. The Rust port works fully without these servers. Links to the documentation
(`https://on-air.dev/docs/`) and the attribution line in the About screen stay.

| C++ feature | C++ source | Server | Status in the Rust port |
|---|---|---|---|
| Crash reports (send a report after a crash) | `core/src/engine/crash_report.cpp` | OnAir crash endpoint | Not ported. The Rust app writes local log files instead (`%LOCALAPPDATA%\OnAir\logs` on Windows), and a panic goes into the log. |
| Update check and the "update" notice | `app/` update notice, `core/src/engine/engine_loops.cpp` | `on-air.dev` | Not ported. |
| Live map share, map account and sign-in, reports, leaderboard | `app/badges/`, `app/ui/settings_table.h` (map settings) | `map.on-air.dev` (`/ingest`, `/api/...`, `/auth/callback`) | Not ported. The local map panel (`onair-geo`) shows decodes on this computer only. |
| Map badges | `core/src/badges/badges_client.cpp`, `app/badges/` | `map.on-air.dev` | Not ported (the first Rust port of the badge logic was removed). |
| OnAir Web: web share, web directory, heartbeat | `app/webshare/`, `server/web/web_directory*.cpp` | `web.on-air.dev` | Not ported. The local remote API and web page of `onair-server` (`onair-remote`) stay; they listen on this computer or the LAN only. |
| Relay for remote access | `app/webshare/webshare.cpp`, `server/web/web_relay.h` | `relay.on-air.dev` | Not ported. |
| Rooms (shared listening rooms) | `app/rooms/` | `rooms.on-air.dev` | Not ported. |
| Plug-in marketplace and store | `core/src/pstore/`, `app/pstore/` | `plugins.on-air.dev` | Not ported. Local plug-ins (`modes/plugins`) and codec plug-ins work from local files. |
| Download mirror | `app/app.h` | `mirror.on-air.dev` | Not ported. Data packs (`onair-store`) use the original sources (CelesTrak, OurAirports), only when the user turns downloads on. |

If one of these features is wanted later, add it as a separate crate that is off by default, and update this table.
