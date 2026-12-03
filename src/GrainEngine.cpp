// SPDX-License-Identifier: GPL-3.0-or-later
// CrossPad GRAIN -- see GrainEngine.hpp.
#include "GrainEngine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace grain {
namespace {

constexpr float kDelayMaxSeconds = 1.05f;   // 1/4 at 60 BPM, and a little
constexpr float kQuiet = 1e-5f;              // below this a block adds nothing
constexpr uint32_t kKillChunk = 8192;        // delay samples zeroed per block by KILL TAILS
constexpr float kDelayBeats[4] = {0.25f, 0.5f, 0.75f, 1.0f};
constexpr int8_t kScales[4][8] = {
    {0},                              // CHR: every semitone
    {0, 2, 3, 5, 7, 8, 10, -1},       // MIN
    {0, 2, 4, 5, 7, 9, 11, -1},       // MAJ
    {0, 3, 5, 7, 10, -1, -1, -1},     // PENTA (minor)
};

float wrap01(float x)
{
    x -= (float)(int)x;
    return x < 0.0f ? x + 1.0f : x;
}

} // namespace

bool Engine::init(uint32_t maxRate)
{
    for (int w = 0; w < 4; ++w) {
        for (int i = 0; i <= kWinLen; ++i) {
            const float x = (float)i / kWinLen;
            float y;
            switch (w) {
            case 0: y = 0.5f - 0.5f * std::cos(2.0f * kPi * x); break;
            case 1: y = 1.0f - std::fabs(2.0f * x - 1.0f); break;
            case 2: y = x < 0.2f ? 0.5f - 0.5f * std::cos(kPi * x / 0.2f)
                      : x > 0.8f ? 0.5f - 0.5f * std::cos(kPi * (1.0f - x) / 0.2f) : 1.0f; break;
            default: y = x < 0.04f ? x / 0.04f : std::exp(-(x - 0.04f) * 5.0f) * (1.0f - x) / 0.96f;
            }
            win_[w][i] = y;
        }
    }
    dLen_ = (uint32_t)((float)maxRate * kDelayMaxSeconds) + 4;
    dl_ = new (std::nothrow) float[dLen_]();
    dr_ = new (std::nothrow) float[dLen_]();
    recLen_ = maxRate;   // a second of slack for the writer
    rec_ = new (std::nothrow) int16_t[recLen_ * 2];
    grain_patch_default(&p_);
    return dl_ && dr_ && rec_;
}

void Engine::prepare(float sampleRate, uint32_t maxFrames)
{
    sr_ = sampleRate > 0.0f ? sampleRate : 44100.0f;
    if (maxFrames > maxFrames_) {
        if (buf_) freeFast(buf_);
        buf_ = allocFast(maxFrames * 2);
        maxFrames_ = buf_ ? maxFrames : 0;
    }
    if (!revOk_) revOk_ = rev_.init(sr_);
    rSizeNow_ = rDampNow_ = -1.0f;
    cutNow_ = -1.0f;
    dampL_.setHz(6000.0f, sr_);
    dampR_.setHz(6000.0f, sr_);
    seen_ = 0xFFFFFFFFu;   // derive again at the new rate
}

/* ── UI side ──────────────────────────────────────────────────────────── */

void Engine::setPatch(const grain_patch_t& p)
{
    const uint32_t s = seq_.load(std::memory_order_relaxed);
    seq_.store(s + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    std::memcpy(&shared_, &p, sizeof p);
    std::atomic_thread_fence(std::memory_order_release);
    seq_.store(s + 2, std::memory_order_relaxed);
}

bool Engine::post(const Event& e)
{
    const uint32_t h = head_.load(std::memory_order_relaxed);
    if (h - tail_.load(std::memory_order_acquire) >= (uint32_t)kRing) return false;
    ring_[h % kRing] = e;
    head_.store(h + 1, std::memory_order_release);
    return true;
}

bool Engine::popGrain(GrainVis& g)
{
    const uint32_t t = gTail_.load(std::memory_order_relaxed);
    if (t == gHead_.load(std::memory_order_acquire)) return false;
    g = gvis_[t % kVisRing];
    gTail_.store(t + 1, std::memory_order_release);
    return true;
}

bool Engine::popRepeat(RepeatVis& r)
{
    const uint32_t t = rTail_.load(std::memory_order_relaxed);
    if (t == rHead_.load(std::memory_order_acquire)) return false;
    r = rvis_[t % kVisRing];
    rTail_.store(t + 1, std::memory_order_release);
    return true;
}

void Engine::setRecording(bool on)
{
    if (on) {
        recTail_.store(recHead_.load(std::memory_order_acquire), std::memory_order_release);
        recOverrun_.store(false, std::memory_order_relaxed);
    }
    recOn_.store(on, std::memory_order_release);
}

uint32_t Engine::readRecording(int16_t* dst, uint32_t maxFrames)
{
    const uint32_t t = recTail_.load(std::memory_order_relaxed);
    const uint32_t avail = recHead_.load(std::memory_order_acquire) - t;
    const uint32_t n = std::min(avail, maxFrames);
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t at = ((t + i) % recLen_) * 2;
        dst[i * 2] = rec_[at];
        dst[i * 2 + 1] = rec_[at + 1];
    }
    recTail_.store(t + n, std::memory_order_release);
    return n;
}

/* ── render side ──────────────────────────────────────────────────────── */

void Engine::pullPatch()
{
    const uint32_t s1 = seq_.load(std::memory_order_acquire);
    if (s1 == seen_ || (s1 & 1u)) return;
    grain_patch_t tmp;
    std::memcpy(&tmp, &shared_, sizeof tmp);
    std::atomic_thread_fence(std::memory_order_acquire);
    if (seq_.load(std::memory_order_relaxed) != s1) return;   // torn: next block
    p_ = tmp;
    seen_ = s1;
    derive();
}

void Engine::derive()
{
    const int16_t* v = p_.v;
    attStep_ = v[GP_ATT] > 0 ? 1000.0f / ((float)v[GP_ATT] * sr_) : 1.0f;
    relStep_ = v[GP_REL] > 0 ? 1000.0f / ((float)v[GP_REL] * sr_) : 1.0f;
    res_ = v[GP_RES] / 100.0f * 0.95f;
    dTime_ = kDelayBeats[std::max(0, std::min(3, (int)v[GP_DTIME]))] * 60.0f / (float)std::max<int16_t>(20, v[GP_BPM]);
    if (!v[GP_RON]) {
        rep_.run = false;
    }
}

void Engine::drain()
{
    uint32_t t = tail_.load(std::memory_order_relaxed);
    const uint32_t h = head_.load(std::memory_order_acquire);
    while (t != h) {
        handle(ring_[t % kRing]);
        ++t;
    }
    tail_.store(t, std::memory_order_release);
}

void Engine::handle(const Event& e)
{
    const bool ron = p_.v[GP_RON] != 0;
    switch (e.cmd) {
    case Cmd::NoteOn: {
        if (e.key < 0 || e.key >= kKeys) return;
        Stream& s = st_[e.key];
        if (e.cut) {
            for (int k = 0; k < kKeys; ++k) {
                if (k == e.key) continue;
                st_[k].on = st_[k].gate = st_[k].frozen = false;
            }
            const uint32_t len = std::max<uint32_t>(1, (uint32_t)(sr_ * 0.005f));
            for (Grain& g : gr_) {
                if (!g.on || g.fade) continue;
                g.fade = len;
                g.dgl = g.gl / (float)len;
                g.dgr = g.gr / (float)len;
            }
            s.on = false;   // the cut pad starts over too
            rep_.run = false;
        }
        if (!s.on) {
            s.env = 0.0f;
            s.scan = 0.0f;
            s.toNext = 0.0f;
        }
        s.on = s.gate = true;
        s.frozen = false;
        s.key = e.key;
        s.slice = e.slice;
        s.semis = e.semis;
        s.vel = e.vel;
        s.order = ++pressCount_;
        if (ron && !rep_.run) {
            rep_.run = true;
            rep_.n = 0;
            rep_.toNext = 0.0f;
            rep_.t = 0.0f;
        }
        break;
    }
    case Cmd::NoteOff: {
        if (e.key < 0 || e.key >= kKeys) return;
        Stream& s = st_[e.key];
        if (!s.on) return;
        if (freeze_) {
            s.frozen = true;
        } else {
            s.gate = false;
            if (ron) s.on = false;
        }
        stopRepeaterIfEmpty();
        break;
    }
    case Cmd::AllOff:
        for (Stream& s : st_) {
            s.gate = s.frozen = false;
            if (ron) s.on = false;
        }
        stopRepeaterIfEmpty();
        break;
    case Cmd::Freeze:
        freeze_ = e.semis != 0;
        if (!freeze_) releaseFrozen();
        break;
    case Cmd::KillTails:
        killTails();
        break;
    case Cmd::SetSample: {
        for (Grain& g : gr_) g.on = false;
        for (Stream& s : st_) s = Stream{};
        rep_.run = false;
        const Sample* old = sample_;
        sample_ = e.sample;
        retired_.store(old, std::memory_order_release);
        break;
    }
    }
}

void Engine::releaseFrozen()
{
    const bool ron = p_.v[GP_RON] != 0;
    for (Stream& s : st_) {
        if (!s.frozen) continue;
        s.frozen = false;
        s.gate = false;
        if (ron) s.on = false;
    }
    stopRepeaterIfEmpty();
}

/// The last held key let go: the sequence ends now, so the next hit starts at step 1.
void Engine::stopRepeaterIfEmpty()
{
    for (const Stream& s : st_) if (s.on && s.gate) return;
    rep_.run = false;
}

void Engine::killTails()
{
    rev_.clear();
    killPos_ = 0;
    killing_ = true;
}

float Engine::regionFrames(int slice, uint32_t& a) const
{
    const int n = p_.mode == GS_EQ8 ? 8 : 16;
    slice = std::max(0, std::min(n - 1, slice));
    const uint32_t rate = sample_->rate, frames = sample_->frames;
    a = std::min(frames - 1, (uint32_t)((uint64_t)p_.bounds[slice] * rate / 1000u));
    const uint32_t b = std::min(frames, (uint32_t)((uint64_t)p_.bounds[slice + 1] * rate / 1000u));
    return b > a ? (float)(b - a) : 1.0f;
}

float Engine::shape(float p, int s)
{
    return s == 1 ? std::pow(p, 2.2f) : s == 2 ? std::round(p * 3.0f) / 3.0f : p;
}

float Engine::quantise(float semis, int scale, bool step)
{
    if (scale <= 0 && !step) return semis;
    const int r = (int)std::lround(semis);
    if (scale <= 0 || scale > 3) return (float)r;
    const int oct = r >= 0 ? r / 12 : -((11 - r) / 12);
    const int deg = r - oct * 12;
    int best = 0, bestD = 99;
    for (int i = 0; i < 8 && kScales[scale][i] >= 0; ++i) {
        for (int o = -12; o <= 12; o += 12) {
            const int d = std::abs(kScales[scale][i] + o - deg);
            if (d < bestD) { bestD = d; best = kScales[scale][i] + o; }
        }
    }
    return (float)(oct * 12 + best);
}

bool Engine::spawn(int slice, float posFrac, float sizeMs, float semis, float amp, int key)
{
    Grain* g = nullptr;
    for (Grain& c : gr_) if (!c.on) { g = &c; break; }
    if (!g || !sample_) return false;
    uint32_t a;
    const float len = regionFrames(slice, a);
    const float start = (float)a + wrap01(posFrac) * len;
    const float rate = std::exp2(semis / 12.0f) * (float)sample_->rate / sr_;
    const float outLen = std::max(16.0f, sizeMs * sr_ / 1000.0f);
    const bool rev = rng_.unit() * 100.0f < (float)p_.v[GP_REV];
    g->pos = (int64_t)((double)start * 4294967296.0);
    g->inc = (int64_t)((double)rate * 4294967296.0) * (rev ? -1 : 1);
    g->wph = 0;
    g->winc = (uint32_t)(4294967296.0 / (double)outLen);
    g->win = (uint8_t)std::max(0, std::min(3, (int)p_.v[GP_WIN]));
    const float pan = rng_.bi() * (float)p_.v[GP_SPREAD] / 100.0f;
    const float k = amp / 32768.0f;
    g->gl = k * std::sqrt(0.5f * (1.0f - pan));
    g->gr = k * std::sqrt(0.5f * (1.0f + pan));
    g->fade = 0;
    g->on = true;

    const uint32_t h = gHead_.load(std::memory_order_relaxed);
    if (h - gTail_.load(std::memory_order_acquire) < (uint32_t)kVisRing) {
        const bool eq8 = p_.mode == GS_EQ8;
        const int keyRegion = eq8 ? key / 2 : key;
        GrainVis& v = gvis_[h % kVisRing];
        v.xMs = (uint16_t)std::min(65535.0f, start * 1000.0f / (float)sample_->rate);
        v.wMs = (uint16_t)std::min(65535.0f, outLen * rate * 1000.0f / (float)sample_->rate);
        v.durMs = (uint16_t)std::max(1.0f, sizeMs);
        v.pitch = (int8_t)std::max(-127L, std::min(127L, std::lround(semis)));
        v.pad = (uint8_t)(keyRegion == slice ? key : (eq8 ? slice * 2 : slice));
        gHead_.store(h + 1, std::memory_order_release);
    }
    return true;
}

void Engine::spawnFromStream(Stream& s)
{
    const int16_t* v = p_.v;
    const float pos = v[GP_POS] / 100.0f + s.scan + rng_.bi() * v[GP_SPRAY] / 200.0f;
    const float semis = v[GP_PITCH] + v[GP_FINE] / 100.0f + s.semis + rng_.bi() * v[GP_PRND];
    const float overlap = v[GP_DENS] * v[GP_SIZE] / 1000.0f;
    const float amp = s.vel * s.env * 0.75f / std::sqrt(std::max(1.0f, overlap));
    spawn(s.slice, pos, v[GP_SIZE], semis, amp, s.key);
}

int Engine::heldKeys(int* idx)
{
    int m = 0;
    for (int i = 0; i < kKeys; ++i) if (st_[i].on && st_[i].gate) idx[m++] = i;
    const int order = p_.v[GP_ORDER];
    if (order == 0 || order == 4) {
        std::sort(idx, idx + m, [this](int a, int b) { return st_[a].order < st_[b].order; });
    } else if (order == 2) {
        std::sort(idx, idx + m, [](int a, int b) { return a > b; });
    }
    return m;   // UP and UPDOWN: already ascending
}

void Engine::repeaterStep()
{
    const int16_t* v = p_.v;
    int idx[kKeys];
    const int m = heldKeys(idx);
    const bool inf = v[GP_REPS] >= 33;
    const uint32_t N = inf ? 16u : (uint32_t)std::max<int16_t>(1, v[GP_REPS]);
    if (m == 0 || (!inf && rep_.n >= N)) {
        rep_.run = false;
        return;
    }
    const uint32_t nn = inf ? rep_.n % 16u : rep_.n;
    const float pr = N < 2 ? 0.0f : (float)nn / (float)(N - 1);
    /* Which held key: STEP x1..x16 counts repeats per key, BAR n keeps a key
     * for n bars of 4/4 at the BPM, whatever the rate and the ramp. */
    const float interval = GRAIN_RATE_BEATS[std::max(0, std::min(6, (int)v[GP_RATE]))] * 60.0f /
                           (float)std::max<int16_t>(20, v[GP_BPM]) * std::exp2(-v[GP_RAMP] / 100.0f * 2.0f * pr);
    const int stepv = std::max<int>(1, std::min<int>(GRAIN_STEP_MAX, v[GP_STEP]));
    uint32_t k;
    if (stepv <= GRAIN_STEP_X_MAX) {
        k = rep_.n / (uint32_t)stepv;
    } else {
        const float bar = 4.0f * 60.0f / (float)std::max<int16_t>(20, v[GP_BPM]);
        k = (uint32_t)((rep_.t + 1e-4f) / (GRAIN_STEP_BARS[stepv - GRAIN_STEP_X_MAX - 1] * bar));
    }
    int pick;
    switch (v[GP_ORDER]) {
    case 3: {   // UPDOWN
        const uint32_t period = m > 1 ? (uint32_t)(2 * m - 2) : 1u;
        const uint32_t ph = k % period;
        pick = idx[ph < (uint32_t)m ? ph : period - ph];
        break;
    }
    case 4: pick = idx[rng_.next() % (uint32_t)m]; break;
    default: pick = idx[k % (uint32_t)m];
    }
    Stream& s = st_[pick];

    const bool skipped = rng_.unit() * 100.0f >= (float)v[GP_PROB];
    const float p = shape(pr, v[GP_SHAPE]);
    auto curve = [&](int k0) { return v[k0] + (v[k0 + 1] - v[k0]) * p; };
    if (!skipped) {
        const float size = curve(GP_C_SIZE0);
        const float dur = std::min(size, interval * v[GP_GATE] / 100.0f * 1000.0f);
        const float bend = quantise(curve(GP_C_PITCH0), v[GP_SCALE], v[GP_SHAPE] == 2);
        const float semis = v[GP_PITCH] + v[GP_FINE] / 100.0f + s.semis + bend + rng_.bi() * v[GP_PRND];
        uint32_t a;
        const float len = regionFrames(s.slice, a);
        const float scanRep = (float)rep_.n * v[GP_SCANREP] / 100.0f * size * (float)sample_->rate / 1000.0f / len;
        const float pos = v[GP_POS] / 100.0f + s.scan + scanRep + rng_.bi() * v[GP_SPRAY] / 200.0f;
        spawn(s.slice, pos, dur, semis, s.vel * curve(GP_C_VOL0) / 100.0f * 0.8f, s.key);
        fx_ = curve(GP_C_FX0) / 100.0f;
    }
    const uint32_t h = rHead_.load(std::memory_order_relaxed);
    if (h - rTail_.load(std::memory_order_acquire) < (uint32_t)kVisRing) {
        RepeatVis& r = rvis_[h % kVisRing];
        r.n = (uint8_t)rep_.n;
        r.key = (uint8_t)s.key;
        r.durMs = (uint16_t)std::max(1.0f, interval * 1000.0f);
        r.skipped = skipped;
        rHead_.store(h + 1, std::memory_order_release);
    }
    ++rep_.n;
    rep_.t += interval;
    rep_.toNext += interval * sr_;
}

void Engine::renderGrains(float* buf, uint32_t n)
{
    if (!sample_) return;
    const int16_t* d = sample_->data;
    const int64_t last = (int64_t)sample_->frames - 1;
    for (Grain& g : gr_) {
        if (!g.on) continue;
        const float* w = win_[g.win];
        int64_t pos = g.pos;
        uint32_t wph = g.wph;
        for (uint32_t i = 0; i < n; ++i) {
            const int64_t ip = pos >> 32;
            if (ip < 0 || ip >= last) { g.on = false; break; }
            const float fr = (float)(uint32_t)pos * 2.3283064e-10f;
            const float x0 = d[ip], x = x0 + fr * ((float)d[ip + 1] - x0);
            const uint32_t wi = wph >> 24;
            const float wf = (float)(wph & 0xFFFFFFu) * (1.0f / 16777216.0f);
            const float y = x * (w[wi] + wf * (w[wi + 1] - w[wi]));
            buf[i * 2] += y * g.gl;
            buf[i * 2 + 1] += y * g.gr;
            pos += g.inc;
            if (g.fade) {
                g.gl -= g.dgl;
                g.gr -= g.dgr;
                if (--g.fade == 0) { g.on = false; break; }
            }
            const uint32_t prev = wph;
            wph += g.winc;
            if (wph < prev) { g.on = false; break; }
        }
        g.pos = pos;
        g.wph = wph;
    }
}

void Engine::advance(uint32_t n)
{
    const float fn = (float)n;
    const bool ron = p_.v[GP_RON] != 0;
    const float scanPerFrame = freeze_ || !sample_ ? 0.0f
                             : p_.v[GP_SCAN] / 100.0f * (float)sample_->rate / sr_;
    for (Stream& s : st_) {
        if (!s.on) continue;
        if (s.gate) {
            s.env = std::min(1.0f, s.env + attStep_ * fn);
        } else {
            s.env -= relStep_ * fn;
            if (s.env <= 0.0f) { s.on = false; continue; }
        }
        if (scanPerFrame != 0.0f) {
            uint32_t a;
            s.scan = wrap01(s.scan + scanPerFrame * fn / regionFrames(s.slice, a));
        }
        if (!ron) s.toNext -= fn;
    }
    if (rep_.run) rep_.toNext -= fn;
}

void Engine::effects(float* b, uint32_t n)
{
    const int16_t* v = p_.v;
    const bool fxOn = rep_.run && v[GP_RON];
    const int tg = v[GP_TG];
    const int type = std::max(0, std::min(2, (int)v[GP_FTYPE]));
    if (!fxOn) fx_ *= 0.9f;

    float cut = v[GP_CUT] / 100.0f;
    if (fxOn && (tg & 1)) cut = type == 2 ? cut + (1.0f - cut) * fx_ : cut * (1.0f - fx_);
    float crush = v[GP_CMIX] / 100.0f;
    if (fxOn && (tg & 2)) crush = std::max(crush, fx_);
    float dSend = v[GP_DSEND] / 100.0f, rSend = v[GP_RSEND] / 100.0f;
    if (fxOn && (tg & 4)) dSend = fx_;
    if (fxOn && (tg & 8)) rSend = fx_;

    const float sm = 0.2f;   // per block, ~7 ms at 64 frames
    cutNow_ = cutNow_ < 0.0f ? cut : cutNow_ + (cut - cutNow_) * sm;
    crushMixNow_ += (crush - crushMixNow_) * sm;
    dSendNow_ += (dSend - dSendNow_) * sm;
    rSendNow_ += (rSend - rSendNow_) * sm;
    dTimeNow_ = dTimeNow_ <= 0.0f ? dTime_ : dTimeNow_ + (dTime_ - dTimeNow_) * 0.05f;
    const float hz = 40.0f * std::pow(450.0f, cutNow_);
    svf_[0].set(hz, res_, sr_);
    svf_[1].set(hz, res_, sr_);

    const float rs = v[GP_RSIZE] / 100.0f, rd = v[GP_RDAMP] / 100.0f;
    if (revOk_ && rs != rSizeNow_) { rSizeNow_ = rs; rev_.setDecay(0.4f + rs * 7.6f); }
    if (revOk_ && rd != rDampNow_) { rDampNow_ = rd; rev_.setDamp(14000.0f * std::pow(0.1f, rd)); }

    const int bits = std::max(4, std::min(16, (int)v[GP_BITS]));
    const uint32_t hold = (uint32_t)std::max<int16_t>(1, v[GP_CRATE]);
    const bool crushOn = crushMixNow_ > 0.001f && (bits < 16 || hold > 1);
    const float q = (float)(1 << (bits - 1)), iq = 1.0f / q;
    const float fb = v[GP_DFB] / 100.0f;
    const bool ping = v[GP_PING] != 0;
    const float dSamp = clampf(dTimeNow_ * sr_, 1.0f, (float)(dLen_ - 2));
    const uint32_t di = (uint32_t)dSamp;
    const float df = dSamp - (float)di;
    const bool delayOn = dl_ && !killing_;

    for (uint32_t i = 0; i < n; ++i) {
        float l = svf_[0].tick(b[i * 2], type), r = svf_[1].tick(b[i * 2 + 1], type);
        if (crushOn) {
            if (crushCount_ == 0) {
                crushHold_[0] = std::round(l * q) * iq;
                crushHold_[1] = std::round(r * q) * iq;
            }
            if (++crushCount_ >= hold) crushCount_ = 0;
            l += (crushHold_[0] - l) * crushMixNow_;
            r += (crushHold_[1] - r) * crushMixNow_;
        }
        float ol = l, orr = r;
        if (delayOn) {
            uint32_t i0 = dPos_ + dLen_ - di;
            if (i0 >= dLen_) i0 -= dLen_;
            const uint32_t i1 = i0 == 0 ? dLen_ - 1 : i0 - 1;
            const float tl = dl_[i0] + df * (dl_[i1] - dl_[i0]);
            const float tr = dr_[i0] + df * (dr_[i1] - dr_[i0]);
            const float il = l * dSendNow_, ir = r * dSendNow_;
            if (ping) {
                dl_[dPos_] = 0.5f * (il + ir) + fb * dampL_.lp(tr);
                dr_[dPos_] = fb * dampR_.lp(tl);
            } else {
                dl_[dPos_] = il + fb * dampL_.lp(tl);
                dr_[dPos_] = ir + fb * dampR_.lp(tr);
            }
            if (++dPos_ == dLen_) dPos_ = 0;
            ol += tl;
            orr += tr;
        }
        if (revOk_) {
            float wl, wr;
            rev_.tick((l + r) * 0.5f * rSendNow_, wl, wr);
            ol += wl;
            orr += wr;
        }
        b[i * 2] = ol;
        b[i * 2 + 1] = orr;
    }

    if (killing_) {   // KILL TAILS: the delay lines zeroed a piece a block, muted meanwhile
        const uint32_t m = std::min(kKillChunk, dLen_ - killPos_);
        if (dl_) std::memset(dl_ + killPos_, 0, m * sizeof(float));
        if (dr_) std::memset(dr_ + killPos_, 0, m * sizeof(float));
        killPos_ += m;
        if (killPos_ >= dLen_) {
            killing_ = false;
            dampL_.reset();
            dampR_.reset();
        }
    }
}

void Engine::render(float* out, uint32_t frames)
{
    pullPatch();
    drain();
    silent_ = true;
    if (!buf_ || frames > maxFrames_) return;

    std::memset(buf_, 0, frames * 2 * sizeof(float));
    const bool ron = p_.v[GP_RON] != 0;
    const float every = sr_ / (float)std::max<int16_t>(1, p_.v[GP_DENS]);
    uint32_t done = 0;
    while (done < frames && sample_) {
        /* What is due now: the streams' next grains, the Repeater's step. */
        if (!ron) {
            for (Stream& s : st_) {
                while (s.on && s.toNext <= 0.0f) {
                    spawnFromStream(s);
                    s.toNext += every;
                }
            }
        }
        while (ron && rep_.run && rep_.toNext <= 0.0f) repeaterStep();

        uint32_t chunk = frames - done;
        if (!ron) {
            for (const Stream& s : st_) {
                if (s.on && s.toNext < (float)chunk) chunk = std::max<uint32_t>(1, (uint32_t)std::ceil(s.toNext));
            }
        } else if (rep_.run && rep_.toNext < (float)chunk) {
            chunk = std::max<uint32_t>(1, (uint32_t)std::ceil(rep_.toNext));
        }
        renderGrains(buf_ + done * 2, chunk);
        advance(chunk);
        done += chunk;
    }

    int active = 0;
    for (const Grain& g : gr_) active += g.on ? 1 : 0;
    active_.store(active, std::memory_order_relaxed);

    /* Idle -- no grain, the tails long gone: the effects are not run, the
     * block stays the zeros it is (a take still gets them). */
    const bool idle = active == 0 && quietFrames_ > (uint32_t)(sr_ * 3.0f) && !killing_;
    float peak = 0.0f;
    if (!idle) {
        effects(buf_, frames);
        for (uint32_t i = 0; i < frames * 2; ++i) {
            const float y = softClip(buf_[i] * 0.9f);
            buf_[i] = y;
            peak = std::max(peak, std::fabs(y));
        }
        if (peak < kQuiet && active == 0) quietFrames_ += frames;
        else quietFrames_ = 0;
    }

    if (recOn_.load(std::memory_order_acquire) && rec_) {
        const uint32_t h = recHead_.load(std::memory_order_relaxed);
        const uint32_t room = recLen_ - (h - recTail_.load(std::memory_order_acquire));
        const uint32_t n = std::min(room, frames);
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t at = ((h + i) % recLen_) * 2;
            rec_[at] = (int16_t)std::lround(buf_[i * 2] * 32767.0f);
            rec_[at + 1] = (int16_t)std::lround(buf_[i * 2 + 1] * 32767.0f);
        }
        if (n < frames) recOverrun_.store(true, std::memory_order_relaxed);
        recHead_.store(h + n, std::memory_order_release);
    }

    if (idle || peak < kQuiet) return;
    for (uint32_t i = 0; i < frames * 2; ++i) out[i] += buf_[i];
    silent_ = false;
}

} // namespace grain
