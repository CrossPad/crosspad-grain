// SPDX-License-Identifier: GPL-3.0-or-later
// CrossPad GRAIN -- see GrainSample.hpp.
#include "GrainSample.hpp"

#include "GrainModel.hpp"

#include "crosspad/audio/WavLayout.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>

namespace grain {
namespace {

void setName(Sample& s, const char* path)
{
    const char* b = std::strrchr(path, '/');
    b = b ? b + 1 : path;
    std::snprintf(s.name, sizeof s.name, "%s", b);
    if (char* dot = std::strrchr(s.name, '.')) *dot = '\0';
}

/// Duration, overview and envelope from the frames.
bool finish(Sample& s)
{
    const uint64_t ms = (uint64_t)s.frames * 1000u / s.rate;
    s.durMs = (uint16_t)std::min<uint64_t>(ms, 65535u);
    for (int c = 0; c < kOverviewCols; ++c) {
        const uint32_t a = (uint32_t)((uint64_t)s.frames * c / kOverviewCols);
        uint32_t b = (uint32_t)((uint64_t)s.frames * (c + 1) / kOverviewCols);
        if (b <= a) b = a + 1;
        const uint32_t step = std::max<uint32_t>(1, (b - a) / 512);
        int lo = 0, hi = 0;
        for (uint32_t i = a; i < b && i < s.frames; i += step) {
            const int v = s.data[i];
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
        s.overview[c * 2] = (int8_t)(lo * 127 / 32768);
        s.overview[c * 2 + 1] = (int8_t)(hi * 127 / 32767);
    }
    s.envLen = (s.frames + kEnvHop - 1) / kEnvHop;
    s.env = new (std::nothrow) uint8_t[s.envLen];
    if (!s.env) return false;
    for (uint32_t h = 0; h < s.envLen; ++h) {
        const uint32_t a = h * kEnvHop, b = std::min(s.frames, a + kEnvHop);
        double sum = 0.0;
        for (uint32_t i = a; i < b; ++i) sum += (double)s.data[i] * s.data[i];
        const float rms = (float)std::sqrt(sum / (double)(b - a)) / 32768.0f;
        const float db = rms > 1e-6f ? 20.0f * std::log10(rms) : -96.0f;
        s.env[h] = (uint8_t)std::lround(std::max(0.0f, std::min(255.0f, (db + 96.0f) * 2.0f)));
    }
    return true;
}

/// Raised to -1 dBFS when the peak is under -6 dB (a quiet take), at most x8.
void normalise(Sample& s)
{
    int peak = 0;
    for (uint32_t i = 0; i < s.frames; ++i) peak = std::max(peak, std::abs((int)s.data[i]));
    if (peak == 0 || peak >= 16384) return;
    const float g = std::min(8.0f, 29204.0f / (float)peak);
    for (uint32_t i = 0; i < s.frames; ++i) s.data[i] = (int16_t)std::lround(s.data[i] * g);
}

float readFrame(const uint8_t* p, const crosspad::WavLayout& L)
{
    const int ch = std::min<int>(L.channels, 2);
    const int bps = L.bits / 8;
    float sum = 0.0f;
    for (int c = 0; c < ch; ++c) {
        const uint8_t* q = p + c * bps;
        float v;
        switch (L.bits) {
        case 8: v = ((int)q[0] - 128) / 128.0f; break;
        case 16: v = (int16_t)(q[0] | q[1] << 8) / 32768.0f; break;
        case 24: v = (int32_t)((uint32_t)q[0] << 8 | (uint32_t)q[1] << 16 | (uint32_t)q[2] << 24) / 2147483648.0f; break;
        default:
            if (L.format == 3) std::memcpy(&v, q, 4);
            else v = (int32_t)((uint32_t)q[0] | (uint32_t)q[1] << 8 | (uint32_t)q[2] << 16 | (uint32_t)q[3] << 24) / 2147483648.0f;
        }
        sum += v;
    }
    return sum / (float)ch;
}

/// Mean |x| over the millisecond starting at @p ms.
float quietness(const Sample& s, uint32_t ms)
{
    const uint32_t a = (uint32_t)((uint64_t)ms * s.rate / 1000u), n = s.rate / 1000u;
    uint32_t sum = 0;
    for (uint32_t i = a; i < a + n && i < s.frames; ++i) sum += (uint32_t)std::abs((int)s.data[i]);
    return (float)sum / (float)(n ? n : 1);
}

uint16_t snapQuiet(const Sample& s, int target, int lo, int hi)
{
    int best = target;
    float bestQ = 1e30f;
    for (int t = std::max(lo, target - 5); t <= std::min(hi, target + 5); ++t) {
        const float q = quietness(s, (uint32_t)t) * (1.0f + 0.05f * (float)std::abs(t - target));
        if (q < bestQ) { bestQ = q; best = t; }
    }
    return (uint16_t)best;
}

/// AUTO: the 15 strongest onsets of the envelope in (s, e), at least 50 ms
/// apart and from the ends; the rest of the 16 slices split the widest gaps.
void autoEdges(const Sample& smp, uint16_t s, uint16_t e, uint16_t* inner)
{
    const float hopMs = (float)kEnvHop * 1000.0f / (float)smp.rate;
    struct Cand { uint16_t ms; int flux; };
    Cand cand[64];
    int nc = 0;
    const uint32_t h0 = (uint32_t)(s / hopMs) + 3, h1 = std::min<uint32_t>(smp.envLen, (uint32_t)(e / hopMs));
    for (uint32_t h = h0; h + 3 < h1; ++h) {
        const int prev = std::min(std::min(smp.env[h - 1], smp.env[h - 2]), smp.env[h - 3]);
        const int flux = (int)smp.env[h] - prev;
        if (flux < 12 || smp.env[h] < 92) continue;   // 6 dB up, above -50 dB
        bool peak = true;
        for (uint32_t k = h - 2; k <= h + 2 && peak; ++k) {
            if (k == h || k < 3) continue;
            const int pk = std::min(std::min(smp.env[k - 1], smp.env[k - 2]), smp.env[k - 3]);
            if ((int)smp.env[k] - pk > flux) peak = false;
        }
        if (!peak) continue;
        const Cand c = {(uint16_t)std::max<float>(s, (float)(h - 1) * hopMs), flux};
        if (nc < 64) cand[nc++] = c;
        else {
            int w = 0;
            for (int i = 1; i < nc; ++i) if (cand[i].flux < cand[w].flux) w = i;
            if (cand[w].flux < flux) cand[w] = c;
        }
    }
    std::sort(cand, cand + nc, [](const Cand& a, const Cand& b) { return a.flux > b.flux; });
    uint16_t pick[16];
    int np = 0;
    for (int i = 0; i < nc && np < 15; ++i) {
        const int ms = cand[i].ms;
        if (ms < s + 50 || ms > e - 50) continue;
        bool ok = true;
        for (int j = 0; j < np && ok; ++j) if (std::abs(ms - (int)pick[j]) < 50) ok = false;
        if (ok) pick[np++] = (uint16_t)ms;
    }
    std::sort(pick, pick + np);
    while (np < 15) {   // the widest gap, halved
        int gi = 0, gw = -1;
        for (int i = 0; i <= np; ++i) {
            const int a = i ? pick[i - 1] : s, b = i < np ? pick[i] : e;
            if (b - a > gw) { gw = b - a; gi = i; }
        }
        const int a = gi ? pick[gi - 1] : s, b = gi < np ? pick[gi] : e;
        std::memmove(&pick[gi + 1], &pick[gi], (size_t)(np - gi) * sizeof pick[0]);
        pick[gi] = (uint16_t)((a + b) / 2);
        ++np;
    }
    std::memcpy(inner, pick, 15 * sizeof pick[0]);
}

} // namespace

Sample::~Sample()
{
    std::free(data);
    delete[] env;
}

Sample* sampleLoadWav(const char* path, std::string& err)
{
    FILE* f = std::fopen(path, "rb");
    if (!f) { err = "CANNOT OPEN"; return nullptr; }
    crosspad::WavLayout L;
    const bool fmtOk = crosspad::wavReadLayout(f, L, true) && L.channels >= 1 && L.rate >= 8000 && L.rate <= 192000 &&
                       (L.bits == 8 || L.bits == 16 || L.bits == 24 || L.bits == 32) &&
                       L.blockAlign >= L.channels * (L.bits / 8) && L.frames > 0;
    if (!fmtOk) { std::fclose(f); err = "NOT A WAV I READ"; return nullptr; }

    std::unique_ptr<Sample> s(new (std::nothrow) Sample);
    if (!s) { std::fclose(f); err = "NO MEMORY"; return nullptr; }
    s->rate = L.rate;
    s->frames = std::min<uint32_t>(std::min<uint32_t>(L.frames, kMaxSeconds * L.rate), kMaxFrames);
    s->data = (int16_t*)std::malloc((size_t)s->frames * sizeof(int16_t));
    if (!s->data) { std::fclose(f); err = "NO MEMORY"; return nullptr; }
    setName(*s, path);

    constexpr uint32_t kChunk = 4096;
    std::unique_ptr<uint8_t[]> buf(new (std::nothrow) uint8_t[kChunk]);
    const uint32_t fb = L.blockAlign, perChunk = kChunk / fb;
    if (!buf || perChunk == 0 || std::fseek(f, (long)L.dataOffset, SEEK_SET) != 0) {
        std::fclose(f);
        err = buf ? "NOT A WAV I READ" : "NO MEMORY";
        return nullptr;
    }
    uint32_t done = 0;
    while (done < s->frames) {
        const uint32_t want = std::min(perChunk, s->frames - done);
        const size_t got = std::fread(buf.get(), fb, want, f);
        for (size_t i = 0; i < got; ++i) {
            const float v = readFrame(buf.get() + i * fb, L);
            s->data[done + i] = (int16_t)std::lround(std::max(-1.0f, std::min(1.0f, v)) * 32767.0f);
        }
        done += (uint32_t)got;
        if (got < want) break;
    }
    std::fclose(f);
    if (done < 256) { err = "TOO SHORT"; return nullptr; }
    s->frames = done;
    normalise(*s);
    if (!finish(*s)) { err = "NO MEMORY"; return nullptr; }
    return s.release();
}

Sample* sampleDemo(uint32_t rate)
{
    std::unique_ptr<Sample> s(new (std::nothrow) Sample);
    if (!s) return nullptr;
    s->rate = rate;
    s->frames = rate * 4;
    s->data = (int16_t*)std::malloc((size_t)s->frames * sizeof(int16_t));
    if (!s->data) return nullptr;
    std::snprintf(s->name, sizeof s->name, "DEMO VOX");

    /* One period of an "ah": harmonics weighted by three formants, read at
     * the note's pitch -- a wavetable, so the board makes it in a few ms. */
    constexpr int kTab = 1024, kHarm = 24;
    std::unique_ptr<float[]> tab(new (std::nothrow) float[kTab + 1]);
    if (!tab) return nullptr;
    const float f0 = 220.0f, fmt[3] = {730.0f, 1090.0f, 2440.0f}, bw[3] = {90.0f, 110.0f, 170.0f}, amp[3] = {1.0f, 0.5f, 0.25f};
    float peak = 0.0f;
    for (int i = 0; i <= kTab; ++i) tab[i] = 0.0f;
    for (int h = 1; h <= kHarm; ++h) {
        float g = 0.0f;
        for (int k = 0; k < 3; ++k) {
            const float d = (h * f0 - fmt[k]) / bw[k];
            g += amp[k] / (1.0f + d * d);
        }
        g += 0.15f / (float)h;
        for (int i = 0; i <= kTab; ++i) tab[i] += g * std::sin(2.0f * 3.14159265f * (float)h * (float)i / kTab);
    }
    for (int i = 0; i <= kTab; ++i) peak = std::max(peak, std::fabs(tab[i]));
    for (int i = 0; i <= kTab; ++i) tab[i] /= peak;

    static const int kNotes[8] = {57, 60, 64, 67, 69, 67, 64, 62};   // A3 C4 E4 G4 A4 G4 E4 D4
    float hzOf[8];
    for (int n = 0; n < 8; ++n) hzOf[n] = 440.0f * std::exp2((kNotes[n] - 69) / 12.0f);
    float ph = 0.0f, vib = 0.0f;
    uint32_t noise = 0x1234567u;
    const uint32_t note = s->frames / 8;
    for (uint32_t i = 0; i < s->frames; ++i) {
        const uint32_t n = i / note, t = i % note;
        const float hz = hzOf[n];
        vib += 5.5f / (float)rate;
        if (vib >= 1.0f) vib -= 1.0f;
        const float tri = 4.0f * std::fabs(vib - 0.5f) - 1.0f;   // a triangle is vibrato enough
        const float v = 1.0f + 0.006f * tri * std::min(1.0f, (float)t / (0.25f * note));
        ph += hz * v / (float)rate;
        if (ph >= 1.0f) ph -= 1.0f;
        const float x = ph * kTab;
        const int xi = (int)x;
        const float tone = tab[xi] + (x - (float)xi) * (tab[xi + 1] - tab[xi]);
        noise ^= noise << 13; noise ^= noise >> 17; noise ^= noise << 5;
        const float breath = ((float)(noise >> 8) / 8388608.0f - 1.0f) * 0.04f;
        const float a = std::min(1.0f, (float)t / (0.03f * rate)), r = std::min(1.0f, (float)(note - t) / (0.08f * rate));
        s->data[i] = (int16_t)std::lround((tone * 0.8f + breath) * a * r * 0.85f * 32767.0f);
    }
    if (!finish(*s)) return nullptr;
    return s.release();
}

void samplePeaks(const Sample& s, uint16_t aMs, uint16_t bMs, int cols, int8_t* mm)
{
    const uint32_t a = std::min<uint32_t>(s.frames, (uint32_t)((uint64_t)aMs * s.rate / 1000u));
    const uint32_t b = std::min<uint32_t>(s.frames, (uint32_t)((uint64_t)bMs * s.rate / 1000u));
    const uint32_t span = b > a ? b - a : 0;
    for (int c = 0; c < cols; ++c) {
        const uint32_t x0 = a + (uint32_t)((uint64_t)span * c / cols);
        uint32_t x1 = a + (uint32_t)((uint64_t)span * (c + 1) / cols);
        if (x1 <= x0) x1 = x0 + 1;
        const uint32_t step = std::max<uint32_t>(1, (x1 - x0) / 256);
        int lo = 0, hi = 0;
        for (uint32_t i = x0; i < x1 && i < b; i += step) {
            const int v = s.data[i];
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
        mm[c * 2] = (int8_t)(lo * 127 / 32768);
        mm[c * 2 + 1] = (int8_t)(hi * 127 / 32767);
    }
}

bool sampleSlice(const Sample& smp, uint8_t mode, uint16_t s, uint16_t e, uint16_t* bounds)
{
    if (e <= s) return false;
    const int n = mode == GS_EQ8 ? 8 : 16;
    bounds[0] = s;
    bounds[n] = e;
    if (mode == GS_AUTO && smp.env) {
        autoEdges(smp, s, e, &bounds[1]);
    } else {
        for (int i = 1; i < n; ++i) bounds[i] = (uint16_t)(s + (uint32_t)(e - s) * i / n);
    }
    for (int i = 1; i < n; ++i) {
        const int lo = bounds[i - 1] + 20, hi = (i + 1 < n ? bounds[i + 1] : e) - 20;
        if (lo < hi) bounds[i] = snapQuiet(smp, std::max(lo, std::min(hi, (int)bounds[i])), lo, hi);
    }
    return true;
}

} // namespace grain
