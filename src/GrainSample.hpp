// SPDX-License-Identifier: GPL-3.0-or-later
// CrossPad GRAIN -- the sample the grains are read from: a WAV off the card
// (or the take REC IN just made, or the demo made at start) held whole in
// PSRAM as mono int16, with what the screen draws and slices by.
//
// A Sample never changes once made: the render reads its frames, the LVGL
// thread its overview, envelope and peaks, with no lock. The glue owns it and
// frees it only after the engine has let go of it (Engine::retired()).
#pragma once

#include <cstdint>
#include <string>

namespace grain {

constexpr int kOverviewCols = 312;     ///< the SAMPLE view's width
constexpr uint32_t kEnvHop = 256;      ///< frames per envelope value
constexpr uint32_t kMaxSeconds = 20;   ///< longer files are cut here
constexpr uint32_t kMaxFrames = 1000000;   ///< 2 MB of PSRAM, whatever the rate

struct Sample {
    int16_t* data = nullptr;
    uint32_t frames = 0;
    uint32_t rate = 44100;
    uint16_t durMs = 0;
    char name[24] = "";
    int8_t overview[kOverviewCols * 2] = {};   ///< min/max pairs, -127..127, the whole sample
    uint8_t* env = nullptr;                    ///< level per kEnvHop frames, 0.5 dB a step above -96 dB
    uint32_t envLen = 0;

    Sample() = default;
    Sample(const Sample&) = delete;
    Sample& operator=(const Sample&) = delete;
    ~Sample();
};

/// The whole file (16/24/32-bit PCM or 32-bit float, any channel count, the
/// first two summed), cut at kMaxSeconds / kMaxFrames, raised to -1 dBFS
/// when its peak is under -6 dB. Null with @p err set when it cannot be read.
Sample* sampleLoadWav(const char* path, std::string& err);

/// "DEMO VOX": four seconds of a sung-sounding melody, made in memory, so the
/// pads play something before any card is read.
Sample* sampleDemo(uint32_t rate);

/// Min/max of [aMs, bMs) in @p cols pairs, -127..127.
void samplePeaks(const Sample& s, uint16_t aMs, uint16_t bMs, int cols, int8_t* minmax);

/// Slice edges between @p s and @p e (ms): 16 or 8 equal slices, or AUTO
/// (16, at the strongest onsets), each inner edge moved to the quietest
/// millisecond within 5 ms. Fills n + 1 values.
bool sampleSlice(const Sample& smp, uint8_t mode, uint16_t s, uint16_t e, uint16_t* bounds);

} // namespace grain
