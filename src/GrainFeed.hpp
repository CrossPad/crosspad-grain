// SPDX-License-Identifier: GPL-3.0-or-later
// CrossPad GRAIN -- what a computer that shows this CrossPad is told
// (crosspad-gui twin/app_feed.h), as bytes. No platform code: tests/ builds it.
//
// What comes in is another program's: each decode checks the length, the
// version and every field, and one that is wrong drops the whole message.
// Numbers are little-endian, written one by one.
#pragma once

#include "GrainModel.hpp"
#include "GrainSample.hpp"

#include <cstddef>
#include <cstdint>

namespace grain_feed {

constexpr uint8_t kVersion = 1;
constexpr uint8_t kState = 'S', kWave = 'W', kFrag = 'F', kMoving = 'M', kPopup = 'P';

enum : uint8_t {
    kFreeze = 1, kKeysOn = 2, kRec = 4, kGrainPage = 8, kCurves = 16,
    kConfirm = 32,      // the "back to the main firmware?" dialog is up
    kBrowser = 64,      // the file explorer is up (its place: twin/place.h)
};

struct Held { uint8_t key, slice, semis; };

/// The screen's list of held pads: false, and nothing done, when it is full.
template <class T, int N>
bool append(T (&list)[N], int& n, const T& v)
{
    if (n < 0 || n >= N) return false;
    list[n++] = v;
    return true;
}

/// The screen as a hand left it, and the patch.
struct State {
    grain_patch_t patch{};
    uint8_t tab = 0, sel = 0, fxsel = 0, lmode = 0, flags = 0;
    int8_t preset = -1;                 // -1 USER
    int8_t selk[4] = {};                // per tab: a parameter, on SAMPLE -1 slice, -2 start, -3 end
    uint16_t phys = 0;                  // pads physically down
    uint16_t recSec = 0;                // how long REC has run
    uint16_t dur = 0;                   // the sample, ms
    char name[24] = "";
    uint8_t nheld = 0;
    Held held[16] = {};
};

/// A parameter's limits, by grain_param_t.
using Range = void (*)(int k, int& mn, int& mx);

constexpr size_t kMaxState = 320;
constexpr size_t kWaveBytes = 2 + grain::kOverviewCols * 2;
constexpr size_t kFragBytes = 6 + grain::kOverviewCols * 2;

constexpr int kMostGrains = 8, kMostRepeats = 4;      // the newest of one message
struct Grain { uint16_t x, w, dur; int8_t pitch; uint8_t pad, age; };
struct Repeat { uint8_t n, key; uint16_t dur; uint8_t skip, age; };
struct Moving {
    uint8_t count = 0, ng = 0, nr = 0;
    Grain grains[kMostGrains] = {};
    Repeat repeats[kMostRepeats] = {};
};
constexpr size_t kMaxMoving = 5 + kMostGrains * 9 + kMostRepeats * 6;

constexpr size_t kPopLabel = 23, kPopValue = 47;
constexpr size_t kMaxPopup = 4 + kPopLabel + kPopValue;

/// Each returns the bytes written into @p out (kMax... of it).
size_t encodeState(const State& s, Range range, uint8_t* out);
size_t encodeWave(const int8_t* overview, uint8_t* out);
size_t encodeFrag(uint16_t a, uint16_t b, const int8_t* minmax, uint8_t* out);
size_t encodeMoving(const Moving& m, uint8_t* out);
size_t encodePopup(const char* label, const char* value, uint8_t* out);

/// False, @p out untouched or not to be used, when the bytes are not one.
bool decodeState(const uint8_t* d, size_t n, Range range, State& out);
bool decodeWave(const uint8_t* d, size_t n, int8_t* overview);
bool decodeFrag(const uint8_t* d, size_t n, uint16_t& a, uint16_t& b, int8_t* minmax);
bool decodeMoving(const uint8_t* d, size_t n, Moving& out);
bool decodePopup(const uint8_t* d, size_t n, char (&label)[kPopLabel + 1], char (&value)[kPopValue + 1]);

} // namespace grain_feed
