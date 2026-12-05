// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The fine-frequency snap of "Auto setup" (app/ui/kit/mode_actions_logic.h): finds a narrow signal near the tuned frequency, leaves noise and wide captures alone.
#include "../../app/ui/kit/mode_actions_logic.h"
#include <cstdio>
#include <cstdlib>
static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
using namespace modeactions;

// a DC-centred frame with noise at -90 dBFS and a 3-bin signal at sigHz
static std::vector<float> frame(size_t n, double fs, double sigHz, float level) {
    std::vector<float> d(n);
    srand(7);
    for (auto& x : d) x = -90.f + (float)(rand() % 100) / 50.f;
    if (level > -200) { const long c = (long)(sigHz / (fs / (double)n) + (double)n / 2); for (long k = -1; k <= 1; k++) d[(size_t)(c + k)] = level - (k ? 3.f : 0.f); }
    return d;
}

int main() {
    const double fs = 1e6; const size_t n = 8192;   // 122 Hz bins
    double out = 0;
    { auto d = frame(n, fs, 7000, -40); CHECK(refineOffsetHz(d, fs, 0, 20e3, &out) && std::fabs(out - 7000) < 250, "finds a signal 7 kHz off: %.0f", out); }
    { auto d = frame(n, fs, -12000, -40); CHECK(refineOffsetHz(d, fs, -10000, 20e3, &out) && std::fabs(out + 12000) < 250, "tuned off-centre, signal 2 kHz lower: %.0f", out); }
    { auto d = frame(n, fs, 0, -300); CHECK(!refineOffsetHz(d, fs, 0, 20e3, &out), "noise only: nothing found"); }
    { auto d = frame(n, fs, 40000, -40); CHECK(!refineOffsetHz(d, fs, 0, 20e3, &out), "a signal outside the window is not chased"); }
    { auto d = frame(n, fs, 100, -40); CHECK(refineOffsetHz(d, fs, 0, 5e3, &out) && std::fabs(out - 100) < 250, "already near: stays near"); }
    { std::vector<float> d(8); CHECK(!refineOffsetHz(d, fs, 0, 20e3, &out), "tiny frame"); }
    { auto d = frame(n, fs, 0, -40); CHECK(!refineOffsetHz(d, fs, 0, 100, &out), "window of under 3 bins"); }
    {   // a digital signal (TETRA-like, flat over 18 kHz) centred 3 kHz off, with its strongest bin near its upper edge: the centre, not that bin
        auto d = frame(n, fs, 0, -300);
        const double bin = fs / (double)n;
        for (long k = -74; k <= 74; k++) d[(size_t)((long)(n / 2) + (long)(3000 / bin) + k)] = -50.f + (float)((k * 37) % 5) * 0.3f;
        d[(size_t)((long)(n / 2) + (long)(3000 / bin) + 66)] = -46.f;
        CHECK(refineOffsetHz(d, fs, 0, 20e3, &out) && std::fabs(out - 3000) < 400, "flat digital signal: its centre (got %.0f)", out);
    }
    {   // a two-humped FSK spectrum (the outer tones of a 4FSK signal at +-1.9 kHz, a dip between them) centred 1 kHz off: the middle of the humps
        auto d = frame(n, fs, 0, -300);
        const double bin = fs / (double)n;
        const long c = (long)(n / 2) + (long)(1000 / bin);
        for (long k = -20; k <= 20; k++) d[(size_t)(c + k)] = -60.f;
        for (long k = -2; k <= 2; k++) { d[(size_t)(c - 16 + k)] = -52.f; d[(size_t)(c + 16 + k)] = -51.f; }
        CHECK(refineOffsetHz(d, fs, 0, 5e3, &out) && std::fabs(out - 1000) < 300, "two-humped FSK: the middle (got %.0f)", out);
    }
    CHECK(snapWindowHz(0.25) == 25e3 || snapWindowHz(0.25) <= 25e3, "narrow window capped");
    CHECK(snapWindowHz(8.0) == 0 && snapWindowHz(2.4) == 0, "a wide capture gets no snap");
    CHECK(snapWindowHz(0.012) >= 2e3, "a very narrow capture still gets a usable window");
    CHECK(snapWindowHz(0) == 0, "no bandwidth, no snap");
    std::printf(failures ? "%d failure(s)\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
