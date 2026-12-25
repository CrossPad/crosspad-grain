// SPDX-License-Identifier: GPL-3.0-or-later
// Host test of the bytes GRAIN sends to a computer that shows the CrossPad:
// round trips, every message cut short, every checked field out of range.
//   c++ -std=c++17 -I../src ../src/GrainFeed.cpp ../src/GrainModel.cpp test_feed.cpp -o test_feed && ./test_feed
#include "GrainFeed.hpp"

#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>

using namespace grain_feed;

namespace {

int failures = 0;
void check(bool ok, const char* what)
{
    if (!ok) { std::printf("FAIL %s\n", what); ++failures; }
}

void range(int k, int& mn, int& mx)
{
    mn = k == GP_BPM ? 60 : -100;
    mx = k == GP_BPM ? 200 : 5000;
}

State sample()
{
    State s;
    grain_patch_default(&s.patch);
    s.tab = 2; s.sel = 15; s.preset = -1; s.fxsel = 3; s.lmode = 3; s.flags = 127;
    s.selk[0] = -3; s.selk[1] = GP_POS; s.selk[2] = GP_RATE; s.selk[3] = GP_COUNT - 1;
    s.phys = 0x8001; s.recSec = 4000; s.dur = 4000;
    std::snprintf(s.name, sizeof s.name, "DEMO VOX");
    s.patch.trim_s = 100; s.patch.trim_e = 3900;
    for (int i = 0; i <= 16; ++i) s.patch.bounds[i] = (uint16_t)(100 + i * 200);
    s.nheld = 2; s.held[0] = {3, 3, 0}; s.held[1] = {15, 7, 15};
    return s;
}

using Decode = std::function<bool(const uint8_t*, size_t)>;

/// Cut anywhere, one byte too long, of another kind or version: not taken.
void cut(const uint8_t* d, size_t n, const Decode& take, const char* what)
{
    check(take(d, n), what);
    for (size_t i = 0; i < n; ++i) check(!take(d, i), "cut short");
    std::vector<uint8_t> b(d, d + n);
    b.push_back(0);
    check(!take(b.data(), b.size()), "too long");
    b.pop_back();
    b[0] ^= 1;
    check(!take(b.data(), b.size()), "other kind");
    b[0] ^= 1;
    b[1] = kVersion + 1;
    check(!take(b.data(), b.size()), "other version");
}

/// @p at set to @p v: not taken.
void bad(const uint8_t* d, size_t n, size_t at, int v, const Decode& take, const char* what)
{
    std::vector<uint8_t> b(d, d + n);
    b[at] = (uint8_t)v;
    check(!take(b.data(), b.size()), what);
}

void state()
{
    const State s = sample();
    uint8_t d[kMaxState];
    const size_t n = encodeState(s, range, d);
    check(n <= kMaxState, "state size");
    State got;
    check(decodeState(d, n, range, got), "state read");
    uint8_t again[kMaxState];
    check(encodeState(got, range, again) == n && !std::memcmp(d, again, n), "state round trip");
    const Decode take = [](const uint8_t* p, size_t len) { State o; return decodeState(p, len, range, o); };
    cut(d, n, take, "state");
    bad(d, n, 2, 4, take, "tab");
    bad(d, n, 3, 16, take, "sel");
    bad(d, n, 4, 9, take, "preset");
    bad(d, n, 5, 4, take, "fxsel");
    bad(d, n, 6, 4, take, "lmode");
    bad(d, n, 7, 128, take, "flags");
    bad(d, n, 8, 0, take, "sample selection");
    bad(d, n, 8, 0xFC, take, "sample selection low");
    for (int i = 1; i < 4; ++i) bad(d, n, 8 + i, GP_COUNT, take, "selected parameter");
    const size_t name = 18;                     // after phys, recSec, dur
    bad(d, n, name, 24, take, "name length");
    bad(d, n, name + 1, '\n', take, "name control");
    const size_t held = name + 1 + 8;
    bad(d, n, held, 17, take, "held count");
    bad(d, n, held + 1, 16, take, "held key");
    bad(d, n, held + 2, 16, take, "held slice");
    bad(d, n, held + 3, 16, take, "held semis");
    bad(d, n, held + 4, s.held[0].key, take, "a key held twice");
    const size_t patch = held + 1 + 2 * 3;
    for (int k = 0; k < GP_COUNT; ++k) bad(d, n, patch + k * 2 + 1, 0x7F, take, "parameter");
    for (int k = 0; k < GP_COUNT; ++k) bad(d, n, patch + k * 2 + 1, 0x80, take, "parameter low");
    const size_t mode = patch + GP_COUNT * 2;
    bad(d, n, mode, 3, take, "mode");
    for (size_t at = mode + 1; at < n; at += 2) bad(d, n, at + 1, 0xFF, take, "a time past the sample");

    State eq8 = s;
    eq8.patch.mode = GS_EQ8;
    const size_t m = encodeState(eq8, range, d);
    check(m == n - 16 && decodeState(d, m, range, got) && got.patch.bounds[8] == s.patch.bounds[8], "EQ8 has 9 edges");
}

void full()
{
    int list[16], n = 0;
    for (int i = 0; i < 16; ++i) check(append(list, n, i), "room");
    check(!append(list, n, 99) && n == 16 && list[15] == 15, "a full list takes no more");

    State s = sample();
    s.nheld = 16;
    for (int i = 0; i < 16; ++i) s.held[i] = {(uint8_t)i, 0, 0};
    uint8_t d[kMaxState];
    State got;
    check(decodeState(d, encodeState(s, range, d), range, got) && got.nheld == 16, "sixteen pads held");
}

void rest()
{
    static int8_t mm[grain::kOverviewCols * 2], out[grain::kOverviewCols * 2];
    for (int i = 0; i < grain::kOverviewCols * 2; ++i) mm[i] = (int8_t)(i % 255 - 127);
    static uint8_t d[kWaveBytes + 8];
    size_t n = encodeWave(mm, d);
    check(decodeWave(d, n, out) && !std::memcmp(mm, out, sizeof mm), "wave round trip");
    cut(d, n, [](const uint8_t* p, size_t len) { return decodeWave(p, len, out); }, "wave");

    uint16_t a = 0, b = 0;
    n = encodeFrag(250, 500, mm, d);
    check(decodeFrag(d, n, a, b, out) && a == 250 && b == 500 && !std::memcmp(mm, out, sizeof mm), "fragment round trip");
    const Decode frag = [](const uint8_t* p, size_t len) { uint16_t x, y; return decodeFrag(p, len, x, y, out); };
    cut(d, n, frag, "fragment");
    n = encodeFrag(500, 500, mm, d);
    check(!frag(d, n), "empty fragment");

    Moving m, got;
    m.count = 32; m.ng = 2; m.nr = 1;
    m.grains[0] = {100, 120, 120, -24, 0, 0};
    m.grains[1] = {65535, 65535, 500, 24, 15, 255};
    m.repeats[0] = {200, 15, 125, 1, 9};
    n = encodeMoving(m, d);
    check(n == 5 + 2 * 9 + 6 && decodeMoving(d, n, got) && got.grains[1].pitch == 24 && got.grains[0].pitch == -24 &&
              got.repeats[0].n == 200 && got.count == 32,
          "moving round trip");
    const Decode mv = [](const uint8_t* p, size_t len) { Moving o; return decodeMoving(p, len, o); };
    cut(d, n, mv, "moving");
    bad(d, n, 2, 33, mv, "count");
    bad(d, n, 3, kMostGrains + 1, mv, "grains");
    bad(d, n, 4, kMostRepeats + 1, mv, "repeats");
    bad(d, n, 5 + 7, 16, mv, "grain pad");
    std::vector<uint8_t> z(d, d + n);
    z[5 + 4] = z[5 + 5] = 0;
    check(!mv(z.data(), z.size()), "grain of no length");
    bad(d, n, 5 + 18 + 1, 16, mv, "repeat key");
    bad(d, n, 5 + 18 + 4, 2, mv, "repeat skip");

    char label[kPopLabel + 1], value[kPopValue + 1];
    n = encodePopup("LOADED", "DEMO VOX", d);
    check(decodePopup(d, n, label, value) && !std::strcmp(label, "LOADED") && !std::strcmp(value, "DEMO VOX"), "popup round trip");
    const Decode pop = [](const uint8_t* p, size_t len) {
        char l[kPopLabel + 1], v[kPopValue + 1];
        return decodePopup(p, len, l, v);
    };
    cut(d, n, pop, "popup");
    bad(d, n, 2, kPopLabel + 1, pop, "label length");
    bad(d, n, 3, 1, pop, "label control");
}

} // namespace

int main()
{
    state();
    full();
    rest();
    std::printf(failures ? "%d failed\n" : "passed\n", failures);
    return failures ? 1 : 0;
}
