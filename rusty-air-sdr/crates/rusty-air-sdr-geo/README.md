# rusty-air-sdr-geo

Geography for RustyAirSDR: locators, distances, tracks of the decode positions,
map tiles, satellite passes and Doppler, the pass scheduler and the airport
table. The map, passes, locator, airports and propagation windows are in
`crates/rusty-air-sdr-app/src/panels/geo.rs`.

Platform package `geo` (see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md)).

## Modules

| Module | What it does |
|---|---|
| `locator` | Maidenhead locators (2 to 10 characters), coordinate text in many forms, degrees-minutes-seconds, the great circle on a sphere (distance, bearings, midpoint). |
| `kin` | The WGS-84 inverse problem (Vincenty) and the speed, track and vertical rate from two fixes, with their errors. |
| `track` | The positions in `Decode::position`, grouped per object (aircraft, ship, station, sonde) with a bounded history, altitude, course and speed. Every mode that gives a position shows on the map. |
| `view` | The map view: centre and zoom, web-mercator mapping, pan, zoom about a point, the tiles that cover the view. |
| `tiles` | Tile maths, the disk cache (`<root>/<source>/z/x/y.png`, a size cap with LRU eviction), the plan of an area download, and a tile service thread. |
| `passes` | Two-line elements, SGP4/SDP4 (the `sgp4` crate), look angles, the pass search, Doppler, a Doppler follower, sub-satellite point, footprint and ground track. |
| `sched` | The pass scheduler for one radio: priority, trimming, lead time, busy windows, daily windows. |
| `airports` | The airport table from OurAirports, search by code, name or city, airports near a position, airband channels (25 kHz and 8.33 kHz). |

## Network

The tile service downloads missing tiles only when the user turns on
"Download missing tiles from OpenStreetMap" in the map settings. This setting is off by
default. Then one download runs at a time, the app sends its own
User-Agent, an area download is limited to `MAX_DOWNLOAD_TILES`, and the map
shows "(c) OpenStreetMap contributors" (OpenStreetMap tile usage policy).
Nothing else in the crate uses the network: elements come from a file or
from text that the user pastes.

## C++ folders replaced

- `core/src/geo`: `maidenhead.cpp`, `passes.cpp`, `pass_sched.cpp`,
  `tilecache.cpp`, `maplayers.cpp` (markers and satellite layers),
  `sat_plan.cpp` (parts), `include/dect2/geo/kinematics.h`.
- `core/src/airports/airports.cpp`.
- `core/src/track`: the track list (replaced by the generic `track` store).
- `core/src/station`: the station position is `rusty_air_sdr_core::Station`.

## Tests

`cargo test -p rusty-air-sdr-geo` (33 tests). They use no network (the tile
downloader is tested against a loopback HTTP server).

- Known locators, edges and poles, round trips over the globe, coordinate
  and DMS text, great circles.
- Vincenty against a known geodesic line, cruise and climb kinematics.
- Tracks from decodes: grouping, derived speed, limits.
- Tile maths, the area plan, PNG round trip and the size cap, the service
  reads the cache and downloads only when allowed.
- SGP4 against the Vallado vectors, TLE parsing, an overhead pass with
  Doppler, a day of passes, a known ISS pass over Vilnius, element age.
- The pass scheduler cases of the C++ `tests/geo/test_pass_sched.cpp`.
- The built-in airport table and search, damaged text, frequency rules.

## Credits and data

- Airports and frequencies: OurAirports (public domain),
  <https://ourairports.com/data/>. Community data: never use it for
  navigation.
- Map tiles: (c) OpenStreetMap contributors, ODbL. Tiles are not in the
  repository.
- SGP4: the `sgp4` crate (MIT), after Vallado et al., "Revisiting
  Spacetrack Report #3".

Dependencies and licences: `sgp4` (MIT), `png` (MIT or Apache-2.0), `ureq`
(MIT or Apache-2.0), `rustls` (Apache-2.0, ISC or MIT), `ring` through
rustls (Apache-2.0 and ISC parts), `webpki-roots` (CDLA-Permissive-2.0
for the root certificate data), `crossbeam-channel` (MIT or Apache-2.0).

## Not ported

- `doppler_fit.cpp`: orbit refinement from a measured Doppler curve.
- `wx_overlay.cpp`: weather radar overlay.
- MBTiles files as a tile source (`test_mbtiles.cpp`).
- `core/src/map`: contact graph and mesh topology (Meshtastic and similar
  network maps), and the call sign prefix table.
- `core/src/track`: `track_imm.cpp` (IMM Kalman filter), `track_hub.cpp`
  (per-protocol aircraft merge), `track_route.cpp` (routes from ACARS
  text, wind field), `track_airports.cpp`.
- `core/src/station`: `heard.cpp` (search of heard stations in the message
  database; needs `rusty-air-sdr-store`) and `fun.cpp`.
- Range plots and the "my location" helpers (GPS input).

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
