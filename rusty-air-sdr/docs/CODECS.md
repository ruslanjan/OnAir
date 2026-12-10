# Voice codecs in the Rust port

The digital voice modes of the Rust port play sound through speech codec plug-ins.
RustyAirSDR does not include, download or ship a patented speech codec. You build the plug-ins on your computer,
and the app loads them when it starts. The plug-in files are the same as the C++ OnAir uses
(`rusty-air-sdr-codec-<id>.dll`, `.so` or `.dylib`), so one set of files serves the two apps.

**Do not commit plug-in files or codec source to this repository.**

Some voice codecs are covered by patents in some countries. To build, install and use them is your choice and
your responsibility. Obey the law of your country on listening to radio traffic. Encrypted calls are never decoded.

## Plug-in ids

| Id | Codec | Modes | Frame that the plug-in gets |
|---|---|---|---|
| `tetra` | TETRA ACELP | TETRA | 137 bytes, one bit per byte, B(1)..B(137) of EN 300 395-2 table 4 |
| `ambe2` | AMBE+2 (3600x2450) | DMR, NXDN, dPMR, P25 phase 2 | 12 bytes: code words C0..C3 (4 x 24 bits), MSB first |
| `ambe` | AMBE (3600x2400) | D-STAR | 12 bytes, the same layout |
| `imbe` | IMBE (7200x4400) | P25 phase 1 | 23 bytes: code words c0..c7 (8 x 23 bits), MSB first |
| `ysf` | AMBE+2 (Yaesu) | Yaesu System Fusion | 7 bytes: the 49 voice bits of V/D mode 2 |
| `aeroambe` | AMBE (4800x3600) | Inmarsat Aero | 12 bytes: the 96 coded bits as received |
| `iridium` | Iridium AMBE | Iridium | 39 bytes: one voice field (two voice frames), 720 samples out |
| `tetrapol` | RP-CELP | TETRAPOL | 16 bytes. The helper builds it only from a source file that you give (see below) |

The interface is the C ABI of `core/include/dect2/codec/speech_codec.h` (`rusty_air_sdr_speech_open`, `rusty_air_sdr_speech_close`,
`rusty_air_sdr_speech_sample_rate`, `rusty_air_sdr_speech_decode`, and `rusty_air_sdr_speech_abi`, which must return 1).
`crates/rusty-air-sdr-codecs` loads the files. A mode crate uses only `rusty_air_sdr_core::codec`.

## Codecs as plugins

A speech codec can also be a plugin: a WebAssembly module with a manifest ([`PLUGINS.md`](PLUGINS.md), "Write a speech
codec"). One plugin file runs on each system. A plugin codec runs in a sandbox: a fault in it gives silence and cannot
stop the program. A native plug-in file of this document runs in a helper process of its own: a fault in it stops only
that codec until the next search, not the program (see "A plug-in that crashes or hangs"). When a native file and a
plugin have the same id, the native file is used.

## Folders that are searched

The first folder that has the file is used:

On Android the app has one codecs folder, in its internal storage. Import the files in the app ("Build the plug-ins for
Android" below); [`ANDROID.md`](ANDROID.md) has the details.

1. The user folder: `%LOCALAPPDATA%\RustyAirSDR\codecs` (Windows), `~/Library/Application Support/RustyAirSDR/codecs` (macOS),
   `~/.local/share/rustyairsdr/codecs` (Linux). `RUSTYAIRSDR_DATA_DIR` changes it.
2. The extra folder of the settings (Help > Voice codecs), or `--codecs <dir>` of `rustyairsdr-cli`.
3. The folder in the environment variable `RUSTYAIRSDR_CODEC_DIR` (else `ONAIR_CODEC_DIR`).
4. The user codecs folder of OnAir SDR (`%LOCALAPPDATA%\OnAir\codecs` and the same places with `OnAir`), so codecs that are
   already installed for OnAir SDR work. RustyAirSDR only reads this folder.
5. `codecs` next to the program.
6. A `codecs` folder that exists beside a folder above the program, at most 6 levels up. If you run the program from
   a source tree, for example `C:\work\onair\RustyAirSDR\rusty-air-sdr\target\release\rustyairsdr.exe`, the app finds `C:\work\onair\codecs`.
   This folder is outside the repository.

In each folder the app looks for the file directly, then in the subfolder of the operating system
(`windows`, `macos` or `linux`).

`rustyairsdr-cli --list-codecs` and Help > Voice codecs show the folders and the status of each id.

## Build the plug-ins (Install helper)

The helpers build the five plug-ins `tetra`, `ambe2`, `ambe`, `imbe` and `ysf` from mbelib-neo 2.6.2 (GPL-2.0-or-later),
at the pinned commit `a3c7bbdae9eb21cbfab57006c1a5daca7bdcba7f`. Each helper shows a notice and asks before it downloads the source.
The wrapper `tools/codec-builder/rusty_air_sdr_codec_wrapper.c` contains no codec.

Run the command in the RustyAirSDR source folder.

**Windows** (MSYS2 with `gcc`, `cmake`, and `ninja` or `mingw32-make`; the script finds MSYS2 in `C:\msys64` and in scoop):

```
powershell -ExecutionPolicy Bypass -File rusty-air-sdr\tools\codecs\build-codecs.ps1 -Ids all
```

Options: `-Out <folder>` puts the files in another folder, `-Yes` accepts the notice without a question,
`-Src <folder or .tar.gz>` uses a source that you already have. Example, for a codecs folder beside the source tree:

```
powershell -ExecutionPolicy Bypass -File rusty-air-sdr\tools\codecs\build-codecs.ps1 -Ids all -Yes -Out C:\work\onair\codecs\windows
```

The script writes `BUILD-INFO.txt` into the output folder: the source, the compiler and the SHA-256 of each file.
The same source, compiler version and options give the same files.

**Linux and macOS** (`git`, `cmake`, a C compiler):

```
bash tools/codec-builder/build-codecs.sh --ids all [--yes] [--out <folder>] [--src <folder>]
```

After the build, press Rescan in Help > Voice codecs. A restart is not necessary.

## Build the plug-ins for Android

A phone cannot build the plug-ins. Build them on a computer (Linux or macOS) and import them in the app.

You need: `git`, `cmake`, `zip` and the Android NDK, r27 or later (Android Studio > SDK Manager > SDK Tools > NDK, or
the zip from <https://developer.android.com/ndk/downloads>). The helper finds the newest NDK in the usual SDK folders
(`~/Android/Sdk/ndk` on Linux, `~/Library/Android/sdk/ndk` on macOS). For an NDK in another folder, set
`ANDROID_NDK_HOME` to that folder (the one that contains `build` and `toolchains`). On Windows, run the helper in WSL
with the Linux NDK. Run the same helper with `--android` in the RustyAirSDR source folder:

```
export ANDROID_NDK_HOME=~/Android/Sdk/ndk/27.2.12479018      # your NDK folder
bash tools/codec-builder/build-codecs.sh --android --ids all
```

The helper shows the notice, asks before it downloads the source, and builds the plug-ins for 64-bit ARM
(`arm64-v8a`, Android 8.0 and later, aligned for 16 kB pages). The result is the folder `rusty-air-sdr-codecs-android` and the
file `rusty-air-sdr-codecs-android.zip` in the current folder.

`--ids all` gives seven plug-ins: `tetra`, `ambe2`, `ambe`, `imbe`, `ysf` (from mbelib-neo), `aeroambe` (from the
mbelib of libaeroambe and `legacy/tools/addons/aeroambe`) and `iridium` (from the codec folder of osmo-ir77, AGPL, and
`tools/codec-builder/rusty_air_sdr_codec_iridium.c`). The helper downloads each source at one fixed commit.

`tetrapol` is different. Its decoder is one file, `onair_codec_tetrapol.c`, in the `source` folder of the codec set of
OnAir SDR. This repository does not contain codec source, and the helper does not download that file. Give it to the
helper, and `all` then also builds `tetrapol`:

```
bash tools/codec-builder/build-codecs.sh --android --ids all --tetrapol-src ~/OnAir-codecs-android-arm64.zip
```

`--tetrapol-src` accepts the file, a folder that contains it (or contains `source/` with it), or the zip of the codec
set. The same ids and the same option work without `--android`, for Linux and macOS. They do not work with `--web`,
and the Windows helper (`build-codecs.ps1`) builds only the five mbelib-neo plug-ins.

Install on the phone:

1. Copy `rusty-air-sdr-codecs-android.zip` to the phone (USB cable, or a cloud folder).
2. In RustyAirSDR: **More > Help > Voice codecs > Import .so or .zip…**, and pick the zip.
3. A line at the bottom of the screen tells which files were installed and which were refused, with the reason.
   The table of the window then shows "working" for each codec.

The app checks each file before it copies it: the name, that it is a 64-bit ARM library, and that it was built for
Android. A library from a desktop Linux (also Linux on ARM) is refused, because Android cannot load it.

### One library in place of the plug-ins (as OnAir SDR for Android)

RustyAirSDR also uses `libmbe-neo.so` (mbelib-neo) or `libmbe.so` (mbelib) directly, on each system: a file with this
name in a codecs folder gives the ids `ambe2`, `ambe`, `imbe` and `ysf`. A zip that you made for OnAir SDR on Android
thus works without change. TETRA voice needs the plug-in `rusty-air-sdr-codec-tetra`. A plug-in file of an id is used before
the library. To build only the library for Android:

```
git clone https://github.com/arancormonk/mbelib-neo && cd mbelib-neo
cmake -S . -B build-android -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE="$ANDROID_NDK_HOME/build/cmake/android.toolchain.cmake" \
      -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-26 \
      -DBUILD_SHARED_LIBS=ON -DMBELIB_BUILD_TESTS=OFF -DMBELIB_BUILD_EXAMPLES=OFF -DMBELIB_WARNINGS_AS_ERRORS=OFF \
      -DCMAKE_SHARED_LINKER_FLAGS="-Wl,-z,max-page-size=16384"
cmake --build build-android
```

Take `build-android/libmbe-neo.so` (keep the name), put it in a zip or copy it as it is, and import it as above.

The `--android` build of the helper and the import on a phone were not tested when this was written (no NDK and no
phone were available).

## TETRA voice

The TETRA mode plays a clear call on the carrier that it receives:

- The traffic channel decoding (TCH/S, EN 300 395-2 clause 5.5) is in `modes/dmr/src/tetra/traffic.rs`.
  The `tetra` plug-in makes the sound.
- A call is played only when its set-up message (D-SETUP or D-CONNECT) said "no encryption" and named the received carrier.
  Bursts that come up to 2 s before the set-up message wait and are played when the message arrives.
- An encrypted call is never decoded. A call whose set-up was not heard is not played. The setting
  "Play calls whose set-up was not heard" changes that; an encrypted call then gives noise, and nothing is decrypted.
- One timeslot is played at a time. The setting "Voice timeslot" selects it (0: the first timeslot with clear voice).
- A call on another carrier of the cell is not played. Tune to that carrier.

The cell table shows the row "Voice": the timeslot that is played, why a call is not played, or that the codec is missing.

## Check that it works

```
rustyairsdr-cli --list-codecs
rustyairsdr-cli --mode tetra --file tetra.cs8 --rate 2000000 --save-audio tetra.wav
rustyairsdr-cli --mode dmr --file dmr.cs8 --rate 2400000 --offset 31400 --save-audio dmr.wav
```

The decodes list shows "TETRA clear voice on timeslot N" and "end of voice ... speech frames" (DMR: "end of voice call").
When the codec is missing, the status line says "voice codec <id> missing".

## A plug-in that crashes or hangs

A plug-in is native code that RustyAirSDR did not build. RustyAirSDR never loads it into its own process. Each plug-in file runs in a
small helper process of its own: the program starts itself again with `--rusty-air-sdr-codec-host <file>` (`rusty_air_sdr_codecs::host`),
and sends each frame to the helper over a pipe.

- A plug-in that crashes or aborts ends only its helper. A plug-in that does not answer within 1.5 s has its helper killed.
  The same happens when a plug-in writes on the standard output, which the helper uses for its answers.
- That codec is then stopped for the rest of the run: its calls give no sound, the codec table shows "stopped" and why,
  and the log has one line. The receiver, the other codecs and the program go on. "Look again" in the codec help
  (`Codecs::rescan`) starts a new helper.
- The messages have size limits: a frame of more than 16 KB is not sent, and at most 16000 samples of one frame are believed.
- Threading: all calls into one plug-in file are made on the one thread of its helper, one after the other. A plug-in
  never sees two calls at the same time, also when two receivers use the same codec.

- Memory (`rusty_air_sdr_codecs::limits`): on Linux and Android the data memory of a helper is at most 256 MB (`RLIMIT_DATA`).
  A plug-in that asks for more gets no memory, its helper ends and only that codec stops, before the computer must swap
  or its out-of-memory killer stops RustyAirSDR. On all Unix systems a crash writes no core file.

What the helper does not do: it sets no processor limit (the 1.5 s time limit of each call stays), and on Windows and
macOS no memory limit yet. The C++ app guards a plug-in with a thread in the same process
(`core/include/dect2/codec/codec_guard.h`); a separate process also survives a fault that a thread cannot catch.
A program that uses the `rusty-air-sdr-codecs` crate calls `rusty_air_sdr_codecs::host::serve_if_requested()` first in `main`, or ships
the `rusty-air-sdr-codec-host` program beside it (or names it in `RUSTYAIRSDR_CODEC_HOST`).
