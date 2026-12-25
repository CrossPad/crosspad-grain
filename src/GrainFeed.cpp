// SPDX-License-Identifier: GPL-3.0-or-later
// CrossPad GRAIN -- see GrainFeed.hpp.
#include "GrainFeed.hpp"

#include <cstring>

namespace grain_feed {
namespace {

struct Writer {
    uint8_t* p;
    size_t n = 0;
    void u8(int v) { p[n++] = (uint8_t)v; }
    void u16(int v) { u8(v & 255); u8((v >> 8) & 255); }
    void text(const char* s, size_t max)
    {
        size_t len = 0;
        while (len < max && s[len]) ++len;
        u8((int)len);
        std::memcpy(p + n, s, len);
        n += len;
    }
};

struct Reader {
    const uint8_t* p;
    size_t n;
    size_t at = 0;
    bool ok = true;
    int u8()
    {
        if (at >= n) { ok = false; return 0; }
        return p[at++];
    }
    int u16()
    {
        const int lo = u8();
        return lo | (u8() << 8);
    }
    int in(int v, int mn, int mx)
    {
        if (v < mn || v > mx) ok = false;
        return ok ? v : mn;
    }
    int b(int mx) { return in(u8(), 0, mx); }
    void text(char* to, size_t max)
    {
        const size_t len = (size_t)b((int)max);
        if (!ok || at + len > n) { ok = false; return; }
        for (size_t i = 0; i < len; ++i)
            if (p[at + i] < 0x20 || p[at + i] == 0x7F) ok = false;
        if (!ok) return;
        std::memcpy(to, p + at, len);
        to[len] = '\0';
        at += len;
    }
    bool head(uint8_t kind) { return u8() == kind && u8() == kVersion && ok; }
    bool done() const { return ok && at == n; }
};

int clamp(int v, int mn, int mx) { return v < mn ? mn : v > mx ? mx : v; }
int slices(const grain_patch_t& p) { return p.mode == GS_EQ8 ? 8 : 16; }

} // namespace

size_t encodeState(const State& s, Range range, uint8_t* out)
{
    Writer w{out};
    w.u8(kState);
    w.u8(kVersion);
    w.u8(s.tab);
    w.u8(s.sel);
    w.u8(s.preset + 1);
    w.u8(s.fxsel);
    w.u8(s.lmode);
    w.u8(s.flags);
    for (int i = 0; i < 4; ++i) w.u8((uint8_t)s.selk[i]);
    w.u16(s.phys);
    w.u16(s.recSec);
    w.u16(s.dur);
    w.text(s.name, sizeof s.name - 1);
    w.u8(s.nheld);
    for (int i = 0; i < s.nheld; ++i) {
        w.u8(s.held[i].key);
        w.u8(s.held[i].slice);
        w.u8(s.held[i].semis);
    }
    for (int k = 0; k < GP_COUNT; ++k) {
        int mn, mx;
        range(k, mn, mx);
        w.u16((uint16_t)(int16_t)clamp(s.patch.v[k], mn, mx));
    }
    w.u8(s.patch.mode);
    w.u16(clamp(s.patch.trim_s, 0, s.dur));
    w.u16(clamp(s.patch.trim_e, 0, s.dur));
    for (int i = 0; i <= slices(s.patch); ++i) w.u16(clamp(s.patch.bounds[i], 0, s.dur));
    return w.n;
}

bool decodeState(const uint8_t* d, size_t n, Range range, State& out)
{
    Reader r{d, n};
    if (!r.head(kState)) return false;
    State s;
    s.tab = (uint8_t)r.b(3);
    s.sel = (uint8_t)r.b(15);
    s.preset = (int8_t)(r.b(8) - 1);
    s.fxsel = (uint8_t)r.b(3);
    s.lmode = (uint8_t)r.b(3);
    s.flags = (uint8_t)r.b(127);
    s.selk[0] = (int8_t)r.in((int8_t)r.u8(), -3, -1);
    for (int i = 1; i < 4; ++i) s.selk[i] = (int8_t)r.b(GP_COUNT - 1);
    s.phys = (uint16_t)r.u16();
    s.recSec = (uint16_t)r.u16();
    s.dur = (uint16_t)r.u16();
    r.text(s.name, sizeof s.name - 1);
    s.nheld = (uint8_t)r.b(16);
    uint32_t keys = 0;
    for (int i = 0; r.ok && i < s.nheld; ++i) {
        s.held[i].key = (uint8_t)r.b(15);
        if (keys & (1u << s.held[i].key)) r.ok = false;      // a pad is held once
        keys |= 1u << s.held[i].key;
        s.held[i].slice = (uint8_t)r.b(15);
        s.held[i].semis = (uint8_t)r.b(15);
    }
    for (int k = 0; k < GP_COUNT; ++k) {
        int mn, mx;
        range(k, mn, mx);
        s.patch.v[k] = (int16_t)r.in((int16_t)r.u16(), mn, mx);
    }
    s.patch.mode = (uint8_t)r.b(GS_AUTO);
    s.patch.trim_s = (uint16_t)r.in(r.u16(), 0, s.dur);
    s.patch.trim_e = (uint16_t)r.in(r.u16(), 0, s.dur);
    for (int i = 0; r.ok && i <= slices(s.patch); ++i) s.patch.bounds[i] = (uint16_t)r.in(r.u16(), 0, s.dur);
    if (!r.done()) return false;
    out = s;
    return true;
}

size_t encodeWave(const int8_t* overview, uint8_t* out)
{
    out[0] = kWave;
    out[1] = kVersion;
    std::memcpy(out + 2, overview, grain::kOverviewCols * 2);
    return kWaveBytes;
}

bool decodeWave(const uint8_t* d, size_t n, int8_t* overview)
{
    // Any byte is a level.
    if (n != kWaveBytes || d[0] != kWave || d[1] != kVersion) return false;
    std::memcpy(overview, d + 2, grain::kOverviewCols * 2);
    return true;
}

size_t encodeFrag(uint16_t a, uint16_t b, const int8_t* minmax, uint8_t* out)
{
    Writer w{out};
    w.u8(kFrag);
    w.u8(kVersion);
    w.u16(a);
    w.u16(b);
    std::memcpy(out + w.n, minmax, grain::kOverviewCols * 2);
    return kFragBytes;
}

bool decodeFrag(const uint8_t* d, size_t n, uint16_t& a, uint16_t& b, int8_t* minmax)
{
    Reader r{d, n};
    if (n != kFragBytes || !r.head(kFrag)) return false;
    const int from = r.u16(), to = r.u16();
    if (to <= from) return false;
    a = (uint16_t)from;
    b = (uint16_t)to;
    std::memcpy(minmax, d + r.at, grain::kOverviewCols * 2);
    return true;
}

size_t encodeMoving(const Moving& m, uint8_t* out)
{
    Writer w{out};
    w.u8(kMoving);
    w.u8(kVersion);
    w.u8(m.count);
    w.u8(m.ng);
    w.u8(m.nr);
    for (int i = 0; i < m.ng; ++i) {
        const Grain& g = m.grains[i];
        w.u16(g.x);
        w.u16(g.w);
        w.u16(g.dur);
        w.u8((uint8_t)g.pitch);
        w.u8(g.pad);
        w.u8(g.age);
    }
    for (int i = 0; i < m.nr; ++i) {
        const Repeat& p = m.repeats[i];
        w.u8(p.n);
        w.u8(p.key);
        w.u16(p.dur);
        w.u8(p.skip);
        w.u8(p.age);
    }
    return w.n;
}

bool decodeMoving(const uint8_t* d, size_t n, Moving& out)
{
    Reader r{d, n};
    if (!r.head(kMoving)) return false;
    Moving m;
    m.count = (uint8_t)r.b(32);
    m.ng = (uint8_t)r.b(kMostGrains);
    m.nr = (uint8_t)r.b(kMostRepeats);
    for (int i = 0; r.ok && i < m.ng; ++i) {
        Grain& g = m.grains[i];
        g.x = (uint16_t)r.u16();
        g.w = (uint16_t)r.u16();
        g.dur = (uint16_t)r.in(r.u16(), 1, 65535);
        g.pitch = (int8_t)r.u8();
        g.pad = (uint8_t)r.b(15);
        g.age = (uint8_t)r.u8();
    }
    for (int i = 0; r.ok && i < m.nr; ++i) {
        Repeat& p = m.repeats[i];
        p.n = (uint8_t)r.u8();
        p.key = (uint8_t)r.b(15);
        p.dur = (uint16_t)r.in(r.u16(), 1, 65535);
        p.skip = (uint8_t)r.b(1);
        p.age = (uint8_t)r.u8();
    }
    if (!r.done()) return false;
    out = m;
    return true;
}

size_t encodePopup(const char* label, const char* value, uint8_t* out)
{
    Writer w{out};
    w.u8(kPopup);
    w.u8(kVersion);
    w.text(label, kPopLabel);
    w.text(value, kPopValue);
    return w.n;
}

bool decodePopup(const uint8_t* d, size_t n, char (&label)[kPopLabel + 1], char (&value)[kPopValue + 1])
{
    Reader r{d, n};
    if (!r.head(kPopup)) return false;
    r.text(label, kPopLabel);
    r.text(value, kPopValue);
    return r.done();
}

} // namespace grain_feed
