# Transcripts and captions: Rust compared with C++

This note compares the Transcripts window of RustyAirSDR with the C++ OnAir SDR
(`app/transcribe/transcribe_app.cpp`, `core/src/transcribe`). It lists each setting,
its default value and the place of the Rust code.

Rust code: `crates/rusty-air-sdr-voice` (`transcribe`, `transcript`, `captions`, `models`) and
`crates/rusty-air-sdr-app/src/panels/audio` (`stt_hub.rs`, `stt_panel.rs`, `stt_settings.rs`).
Menu: Radio > Transcripts and Radio > Captions.

## The speech engine: the one design difference

The C++ app links whisper.cpp as a library and loads Moonshine libraries on Linux.
The Rust port does not link a C++ library (no cmake, no C++ compiler for the build).
It runs a speech program that the user installed:

| Engine in the list | C++ | Rust |
| --- | --- | --- |
| Whisper | whisper.cpp linked into the app | The `whisper-cli` program of whisper.cpp, one run for each transmission, with a model of the models folder. Same decoder settings: no context, no time stamps, non-speech tokens suppressed, the domain prompt. The text, the language and the confidence come from the "full JSON" output. |
| Moonshine | Runtime libraries in the models folder, Linux desktop only | Not ported. Use "Other program" with a Moonshine command line program. |
| Other program | Not available | Any program that reads a 16 kHz WAV file and prints the text. Arguments: `{wav}`, `{lang}`, `{threads}`, `{prompt}`, `{task}`. No confidence value. |

Results of this design:

- The program loads the model for each transmission. A small model (`tiny.en`, `base.en`) is the correct selection for a single-board computer.
- No speech code runs in the app while nobody speaks. A crash of the speech program cannot stop the receiver.
- The setting "Program" is new (Speech model tab). The status line tells you when the program is not found.

## Transcription tab

| Setting | C++ key | Default | Rust |
| --- | --- | --- | --- |
| Engine | `txModel` prefix | Whisper | Same (Whisper, Other program) |
| Model | `txModel` | `tiny.en` | Same. Installed catalogue models and `file:<name>` user files. A model that you put in the folder is selected automatically. |
| Transcribe speech | `txEnabled` | on | Same |
| Airband channels | `txAirband` | on | Same. The C++ app transcribes each channel of the multi-channel airband receiver. Rust transcribes the tuned airband channel. |
| Marine VHF | `txMarine` | on | Same |
| Audio (transcribe what I am listening to) | `txOther` | on | Same |
| Table headings (7) | `txColumns` | UTC, channel, text, aircraft, confidence | Same 7 columns and defaults |
| Language (16) | `txLang` | English | Same list |
| Translate to English | `txTranslate` | off | Same rules: multilingual model, language not English, second pass, skipped when the engine is slower than 0.8 x real time. The preference stays when the model cannot translate. |
| CPU threads | `txThreads` | 2 (1 to 8) | Same |
| Keep transcripts (days) | `txDays` | 7 (1 to 90) | Same. At most 20000 entries. |

## Subtitles and captions tab

| Setting | C++ key | Default | Rust |
| --- | --- | --- | --- |
| Make captions | `capOn` | on | Same |
| Save .srt and .vtt next to audio recordings | `capSave` | on | Same. The times start at the start of the recording. |
| Sources (23) | `capModes` | all | Same 23 names. Each maps to the Rust mode ids (table below). |
| TV subtitles | `capSource` | Generated where the station has none | The setting is kept. The Rust app does not show station subtitles on the picture yet, so generated captions show in the Captions window for TV modes. |
| Caption text | `capShow` | As spoken | Same (as spoken, English translation, both) |
| Caption size, percent | `capSize` | 100 (60 to 250) | Same |
| Background, percent | `capBg` | 75 | Same |
| Lines | `capLines` | 2 (1 to 4) | Same |
| At the top of the picture | `capTop` | off | Kept for the TV overlay. The Captions window is a window that you move. |

Caption sources and their Rust modes:

| Source | Rust mode ids |
| --- | --- |
| FM broadcast | `fm` |
| AM broadcast | `am`, `shortwave`, `cquam` |
| DAB / DAB+ | `dab` |
| DRM | `drm` |
| HD Radio | `hd_radio` |
| CDR | `cdr` |
| DVB-T/T2 TV | `dvb` |
| DVB-S/S2 TV | `dvbs` |
| DVB-C TV | `dvb_c`, `dvb_c2` |
| ATSC TV | `atsc` |
| ATSC 3.0 TV | `atsc_3_0` |
| ISDB-T TV | `isdb_t` |
| DTMB TV | `dtmb` |
| Analog TV | `analog_tv` |
| MAC TV | `mac` |
| Amateur voice (SSB, FM) | `usb`, `lsb`, `nfm`, `simplex_fm` |
| QO-100 | `qo_100` (no such voice mode in Rust yet) |
| DMR | `dmr` |
| NXDN | `nxdn` |
| P25 | `p25`, `p25_phase_2` |
| dPMR / PMR446 | `dpmr_pmr446` |
| M17 | `m17` |
| D-STAR | `d_star` |

## Speech model tab

| Item | C++ | Rust |
| --- | --- | --- |
| Models folder, Open folder | data folder `/models` | `~/RustyAirSDR/models` |
| Catalogue | tiny.en, base.en, small.en, tiny, base, small | Same files, sizes and SHA-256 values |
| Download | From `huggingface.co/ggerganov/whisper.cpp`, after a question, `.part` file, size and SHA-256 checked | Same. This is not a RustyAirSDR server. |
| Other installed models | `*.bin` files in the folder | Same |
| Engine information, Processing | Library version, counters, speed | Counters and speed. No library version (no library). |

## The window, the exports and the files

| Item | C++ | Rust |
| --- | --- | --- |
| Status line | Plain words, three levels | Same texts where they apply |
| Privacy notice | Once, before first use | Same text |
| Search, search scope, frequency filter | All, Channel, Text, Aircraft | Same |
| Copy all shown, Export txt / srt / json / csv, Delete all | Yes | Same formats. CSV has the UTF-8 mark. |
| Transcript file | `transcripts/transcripts.jsonl` | `~/RustyAirSDR/transcripts/transcripts.jsonl`, same line format: a C++ file can be copied in. |
| Captions window, Save SRT, Save VTT | `captions/rusty_air_sdr_captions_...` | `~/RustyAirSDR/captions/rustyairsdr_captions_...` |
| Table | 600 rows, wrapped text | 600 rows, one line each (only the rows on the screen are drawn). Point at a row to see all the text; click to copy. |

## Not ported

- Moonshine engine (see above).
- Transcripts shared to the RustyAirSDR map server (`voiceForTrack`): a RustyAirSDR server feature. See `NOT_PORTED_SERVER_FEATURES.md`.
- One transcript for each channel of the multi-channel airband receiver, the caption strip of the airband screen, and the "Voice" section of an aircraft. The store has the functions for them (`for_aircraft`, `set_resolver`, `feed` with a source for each channel); the airband and ADS-B panels do not call them yet.
- Captions drawn on the TV picture and the selection between station subtitles and generated captions on the picture.
- The language that the model heard for the AM smart tuner (`latestLanguage`) and the airband lines for the ATIS tracker (`airbandSince`).
