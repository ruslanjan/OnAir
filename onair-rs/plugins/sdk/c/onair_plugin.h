/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors */

/*
 * RustyAirSDR plugin interface, version 1, for plugins in C or C++.
 * Read onair-rs/docs/PLUGINS.md first.
 *
 * Build (clang 11 or later, no C library is necessary):
 *   clang --target=wasm32 -O2 -nostdlib -Wl,--no-entry -Wl,--export-dynamic \
 *         -o my_plugin.wasm my_plugin.c
 *
 * Text is UTF-8 with a length (no zero at the end). All numbers are little-endian.
 */
#ifndef ONAIR_PLUGIN_H
#define ONAIR_PLUGIN_H

#include <stddef.h>
#include <stdint.h>

#define ONAIR_PLUGIN_ABI 1
#define ONAIR_IMPORT(name) __attribute__((import_module("onair"), import_name(#name)))
#define ONAIR_EXPORT(name) __attribute__((export_name(#name)))

/* ---- Functions of the host (the plugin calls them). ---- */

/* level: 0 error, 1 warning, 2 information, 3 debug. */
ONAIR_IMPORT(log) void onair_log(int32_t level, const char* line, size_t len);
/* snr_db: NaN when it is not known. */
ONAIR_IMPORT(status) void onair_status(const char* text, size_t len, int32_t locked, float snr_db);
ONAIR_IMPORT(decode_begin) void onair_decode_begin(const char* summary, size_t len);
ONAIR_IMPORT(decode_field) void onair_decode_field(const char* key, size_t key_len, const char* value, size_t value_len);
ONAIR_IMPORT(decode_position) void onair_decode_position(double lat, double lon);
ONAIR_IMPORT(decode_end) void onair_decode_end(void);
ONAIR_IMPORT(text) void onair_text(const char* channel, size_t channel_len, const char* text, size_t len);
/* Mono audio, -1 to 1. */
ONAIR_IMPORT(audio) void onair_audio(const float* samples, size_t count, int32_t rate);
/* columns and cells: the items with a tab ('\t') between them. */
ONAIR_IMPORT(table_define) void onair_table_define(const char* key, size_t key_len, const char* title, size_t title_len,
                                                   const char* columns, size_t columns_len);
ONAIR_IMPORT(table_row) void onair_table_row(const char* key, size_t key_len, const char* cells, size_t cells_len);
ONAIR_IMPORT(table_clear) void onair_table_clear(const char* key, size_t key_len);
/* rgba: width * height * 4 bytes. */
ONAIR_IMPORT(image) void onair_image(const char* key, size_t key_len, const char* title, size_t title_len,
                                     int32_t width, int32_t height, const uint8_t* rgba, int32_t partial);
/* A speech codec of the program. The handle is more than 0; 0: the codec is not installed. */
ONAIR_IMPORT(codec_open) int32_t onair_codec_host_open(const char* id, size_t len);
ONAIR_IMPORT(codec_sample_rate) int32_t onair_codec_host_sample_rate(int32_t handle);
ONAIR_IMPORT(codec_decode) int32_t onair_codec_host_decode(int32_t handle, const uint8_t* coded, size_t len,
                                                          int16_t* pcm, size_t max_samples);
ONAIR_IMPORT(codec_close) void onair_codec_host_close(int32_t handle);

/* ---- Functions of the plugin (the program calls them). ---- */

/* Necessary: must return ONAIR_PLUGIN_ABI. */
ONAIR_EXPORT(onair_abi) int32_t onair_abi(void);
/* Necessary: a buffer of `size` bytes for the input of the program; 0 when there is no memory. */
ONAIR_EXPORT(onair_alloc) void* onair_alloc(size_t size);

/* A plugin with modes. index: the number of the [[mode]] table. Return 0 when the mode started. */
ONAIR_EXPORT(onair_mode_open) int32_t onair_mode_open(int32_t index, double sample_rate);
/* iq: count pairs of float (I, Q). */
ONAIR_EXPORT(onair_mode_process) void onair_mode_process(const float* iq, size_t count);
/* Optional. Return 0 to accept the value. */
ONAIR_EXPORT(onair_mode_param) int32_t onair_mode_param(const char* key, size_t key_len, const char* value, size_t value_len);
/* Optional. */
ONAIR_EXPORT(onair_mode_tuning) void onair_mode_tuning(double center_hz, double offset_hz);
ONAIR_EXPORT(onair_mode_reset) void onair_mode_reset(void);
ONAIR_EXPORT(onair_mode_flush) void onair_mode_flush(void);

/* A plugin with codecs. index: the number of the [[codec]] table. Return 0 when the decoder started. */
ONAIR_EXPORT(onair_codec_open) int32_t onair_codec_open(int32_t index);
/* Return the count of samples written to pcm (at most max_samples); 0 for a bad frame. */
ONAIR_EXPORT(onair_codec_decode) int32_t onair_codec_decode(const uint8_t* coded, size_t len, int16_t* pcm, size_t max_samples);

#endif
