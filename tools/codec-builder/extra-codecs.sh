# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# shellcheck shell=bash

# Part of build-codecs.sh (it reads this file): the plug-ins that do not use mbelib-neo.
#   aeroambe  Inmarsat Aero voice. Plug-in source: legacy/tools/addons/aeroambe (in this repository).
#             Vocoder: the mbelib of libaeroambe, which the script downloads after your "yes".
#   iridium   Iridium voice. Wrapper: rusty_air_sdr_codec_iridium.c (next to this file, no codec in it).
#             Vocoder: the codec folder of osmo-ir77, which the script downloads after your "yes".
#   tetrapol  TETRAPOL voice. The decoder is one file, onair_codec_tetrapol.c, of the OnAir SDR codec set.
#             This repository does not contain it and the script does not download it: give it with --tetrapol-src.
# The main script sets: HERE WORK OUTDIR EXT SHARED CCBIN DONE ARG_TETRAPOL, and the function die.

AERO_URL="https://github.com/jontio/libaeroambe"
AERO_PIN="df7eebf17ca6396cc545bff4869dbeccc1e7dfcd"   # MIT; the mbelib in it is ISC
IR77_URL="https://gitea.osmocom.org/satellite/osmo-ir77"
IR77_PIN="6ac44638983f26e5adbb996c7dede554a4b5caba"   # AGPL-3.0-or-later
AERO_ADDON="$HERE/../../legacy/tools/addons/aeroambe"
IR77_WRAPPER="$HERE/rusty_air_sdr_codec_iridium.c"
TETRAPOL_C=""; TETRAPOL_NAME="onair_codec_tetrapol.c"

# Find the TETRAPOL decoder file from --tetrapol-src: the file, a folder with it (or with source/ in it), or the codec set zip.
# It only looks: nothing is unpacked before the "yes".
tetrapol_find() {
  local src="$ARG_TETRAPOL" d
  [ -n "$src" ] || return 1
  if [ -f "$src" ]; then
    case "$src" in *.zip|*.ZIP) TETRAPOL_C="zip:$src" ;; *) TETRAPOL_C="$src" ;; esac
    return 0
  fi
  for d in "$src" "$src/source"; do
    if [ -f "$d/$TETRAPOL_NAME" ]; then TETRAPOL_C="$d/$TETRAPOL_NAME"; return 0; fi
  done
  return 1
}

# Lines for the notice of the main script, one block for each chosen plug-in.
extra_notice() {   # $1 = id
  case "$1" in
    aeroambe) echo " - aeroambe: the script will download libaeroambe from $AERO_URL"
              echo "   at commit $AERO_PIN (MIT; the mbelib in it is ISC and has a patent notice)." ;;
    iridium)  echo " - iridium: the script will download osmo-ir77 from $IR77_URL"
              echo "   at commit $IR77_PIN (AGPL-3.0-or-later). The plug-in that you build has that licence." ;;
    tetrapol) echo " - tetrapol: the script will compile the decoder file that you gave (${TETRAPOL_C#zip:})."
              echo "   Nothing is downloaded for it." ;;
  esac
}

# Download one repository at one commit. The script stops if the commit is not the pinned one.
fetch_pinned() {   # $1 = URL, $2 = commit, $3 = folder
  [ -d "$3" ] && return 0
  echo "Fetching $1 ..."
  git clone --quiet "$1" "$3" || { echo "  download failed: $1"; return 1; }
  git -C "$3" checkout --quiet "$2" || { echo "  pinned commit not found: $2"; return 1; }
  [ "$(git -C "$3" rev-parse HEAD)" = "$2" ] || { echo "  commit check failed: $1"; return 1; }
}

# Compile and copy one plug-in. All the functions except the four of the plug-in ABI stay hidden.
extra_cc() {   # $1 = id, then the compiler arguments
  local id="$1" out; shift
  out="$WORK/rusty-air-sdr-codec-$id.$EXT"
  # shellcheck disable=SC2086
  if "$CCBIN" $SHARED -fPIC -O2 -fvisibility=hidden -w "$@" -lm -o "$out" 2>"$WORK/cc-$id.log"; then
    cp "$out" "$OUTDIR/" && DONE="$DONE $id"
  else
    tail -n 20 "$WORK/cc-$id.log"; echo "  plug-in $id failed (see above)"
  fi
}

build_aeroambe() {
  local m f srcs=""
  [ -f "$AERO_ADDON/onair-codec-aeroambe.c" ] || { echo "  aeroambe: $AERO_ADDON was not found (use the whole repository)"; return; }
  fetch_pinned "$AERO_URL" "$AERO_PIN" "$WORK/aero" || return
  m="$(dirname "$(find "$WORK/aero" -name ambe4800x3600.c | head -n 1)")"
  [ -f "$m/mbelib.c" ] || { echo "  aeroambe: mbelib was not found in the download"; return; }
  for f in ambe3600x2400 ambe3600x2450 ambe4800x3600 ecc imbe7100x4400 imbe7200x4400 mbelib; do srcs="$srcs $m/$f.c"; done
  # the files of mbelib are compiled into the plug-in, so the phone or computer needs no libmbe for it
  # shellcheck disable=SC2086
  extra_cc aeroambe -DMBE_STATIC=1 -I"$m" -I"$AERO_ADDON" $srcs "$AERO_ADDON/onair-codec-aeroambe.c"
}

build_iridium() {
  local c f srcs=""
  [ -f "$IR77_WRAPPER" ] || { echo "  iridium: rusty_air_sdr_codec_iridium.c was not found next to the script"; return; }
  fetch_pinned "$IR77_URL" "$IR77_PIN" "$WORK/ir77" || return
  c="$WORK/ir77/codec"
  [ -f "$c/ambe.h" ] || { echo "  iridium: the codec folder was not found in the download"; return; }
  for f in ambe ecc frame math synth tables tone; do srcs="$srcs $c/$f.c"; done
  # shellcheck disable=SC2086
  extra_cc iridium -I"$c" $srcs "$IR77_WRAPPER"
}

build_tetrapol() {
  local c="$TETRAPOL_C"
  case "$c" in
    zip:*)
      command -v unzip >/dev/null 2>&1 || { echo "  tetrapol: install unzip, or unpack the zip and give the folder"; return; }
      mkdir -p "$WORK/tetrapol"
      unzip -p "${c#zip:}" "source/$TETRAPOL_NAME" >"$WORK/tetrapol/$TETRAPOL_NAME" 2>/dev/null
      c="$WORK/tetrapol/$TETRAPOL_NAME"
      [ -s "$c" ] || { echo "  tetrapol: source/$TETRAPOL_NAME is not in that zip"; return; }
      ;;
  esac
  extra_cc tetrapol "$c"
}

build_extra() {   # $1 = id
  echo "Building plug-in $1 ..."
  case "$1" in
    aeroambe) build_aeroambe ;;
    iridium)  build_iridium ;;
    tetrapol) build_tetrapol ;;
  esac
}
