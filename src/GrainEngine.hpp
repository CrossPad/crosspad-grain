// SPDX-License-Identifier: GPL-3.0-or-later
// CrossPad GRAIN -- the audio side: up to 32 grains read out of the sample,
// spawned by the pads' streams (Repeater off) or by the Repeater's steps (on),
// then filter, crush, delay and reverb. Plain C++: the board runs it as an
// IAudioNode on the render core, the host tests render it into a WAV.
//
// Threads: the patch comes over a seqlock (setPatch(), the LVGL thread, every
// change), pad notes and the rest through post() -- a single-producer ring the
// render drains at the top of each block. What the screen draws (each grain
// started, each Repeater step) comes back through two rings the glue drains on
// the LVGL thread.
//
// The Repeater, as the prototype's grain-engine.js E.rep:
//   interval(n) = rate x 60 / BPM x 2^(-RAMP / 100 x 2 x progress)
//   curves are evaluated at shape(progress)
//   pitch is quantised when SCALE != CHR or SHAPE = STEP
// Each step plays one grain of the curve's SIZE, gated to GATE of the step,
// at the curve's PITCH and VOLUME; the FX curve drives what GP_TG picks.
#pragma once

#include "GrainDsp.hpp"
#include "GrainModel.hpp"
#include "GrainSample.hpp"

#include <atomic>
#include <cstdint>

namespace grain {

constexpr int kMaxGrains = 32;
constexpr int kKeys = 16;

enum class Cmd : uint8_t { NoteOn, NoteOff, AllOff, Freeze, KillTails, SetSample };

struct Event {
    Cmd cmd;
    int8_t key = 0;     ///< pad 0..15
    int8_t slice = 0;   ///< region index into the patch's bounds
    int8_t semis = 0;   ///< KEYS offset; Freeze: 1 on
    float vel = 1.0f;
    bool cut = false;   ///< NoteOn: every other key stops now (grains fade in 5 ms), the Repeater starts over
    const Sample* sample = nullptr;
};

/// A grain started, for the dots on the screen.
struct GrainVis { uint16_t xMs, wMs, durMs; int8_t pitch; uint8_t pad; };
/// A Repeater step, for the bars and the pad flash.
struct RepeatVis { uint8_t n, key; uint16_t durMs; bool skipped; };

class Engine {
public:
    /// The delay lines and the recording ring (PSRAM on the board), the
    /// reverb (internal RAM), for rates up to @p maxRate. False when short of
    /// memory.
    bool init(uint32_t maxRate);
    /// The render's rate and its largest block.
    void prepare(float sampleRate, uint32_t maxFrames);
    /// Adds @p frames of interleaved stereo into @p out. The audio callback.
    void render(float* out, uint32_t frames);
    /// True when the last render added nothing.
    bool silent() const { return silent_; }

    /// From the UI thread only.
    void setPatch(const grain_patch_t& p);
    bool post(const Event& e);
    /// The sample the render let go of after a SetSample, once: the caller
    /// frees it. Null while none is waiting.
    const Sample* retired() { return retired_.exchange(nullptr, std::memory_order_acq_rel); }

    bool popGrain(GrainVis& g);
    bool popRepeat(RepeatVis& r);
    int activeGrains() const { return active_.load(std::memory_order_relaxed); }
    uint32_t sampleRate() const { return (uint32_t)sr_; }

    /// REC: the output, as int16 stereo, into a ring the caller drains.
    void setRecording(bool on);
    uint32_t readRecording(int16_t* dst, uint32_t maxFrames);
    bool recordingOverrun() const { return recOverrun_.load(std::memory_order_relaxed); }

private:
    struct Stream {
        bool on = false;        ///< sounding (attack, held or releasing)
        bool gate = false;      ///< the pad is down (or held by freeze)
        bool frozen = false;    ///< released while freeze was on
        int8_t key = 0, slice = 0, semis = 0;
        float vel = 1.0f;
        float env = 0.0f;       ///< the stream's level, 0..1
        float scan = 0.0f;      ///< position offset in the region, 0..1
        float toNext = 0.0f;    ///< frames to its next grain
        uint32_t order = 0;     ///< press order, for ORDER = PLAYED
    };
    struct Grain {
        bool on = false;
        int64_t pos = 0;        ///< 32.32 frames into the sample
        int64_t inc = 0;        ///< 32.32 per output frame, negative reversed
        uint32_t wph = 0, winc = 0;   ///< window phase, 0..2^32 over the grain
        uint8_t win = 0;
        float gl = 0.0f, gr = 0.0f;
        uint32_t fade = 0;      ///< frames left of a cut's fade, 0 = none
        float dgl = 0.0f, dgr = 0.0f;
    };
    struct Rep {
        bool run = false;
        uint32_t n = 0;
        float toNext = 0.0f;
        float t = 0.0f;         ///< seconds from the first step to this one (STEP = BAR n)
    };
    static constexpr int kRing = 64;
    static constexpr int kVisRing = 64;
    static constexpr int kWinLen = 256;

    void drain();
    void handle(const Event& e);
    void pullPatch();
    void derive();
    void renderGrains(float* buf, uint32_t frames);
    void advance(uint32_t frames);
    void spawnFromStream(Stream& s);
    void repeaterStep();
    bool spawn(int slice, float posFrac, float sizeMs, float semis, float amp, int key);
    void releaseFrozen();
    void stopRepeaterIfEmpty();
    int heldKeys(int* idx);
    void effects(float* buf, uint32_t frames);
    void killTails();
    float regionFrames(int slice, uint32_t& a) const;
    static float shape(float p, int s);
    static float quantise(float semis, int scale, bool step);

    // the patch: seqlock, UI -> render
    grain_patch_t shared_{};
    std::atomic<uint32_t> seq_{0};
    uint32_t seen_ = 0xFFFFFFFFu;
    grain_patch_t p_{};   // the render's copy

    const Sample* sample_ = nullptr;
    float sr_ = 44100.0f;
    uint32_t maxFrames_ = 0;
    float* buf_ = nullptr;   // the grains' sum, maxFrames stereo
    Rng rng_;
    Stream st_[kKeys];
    Grain gr_[kMaxGrains];
    Rep rep_;
    uint32_t pressCount_ = 0;
    bool freeze_ = false;
    bool silent_ = true;
    float win_[4][kWinLen + 1];

    // derived from the patch (pullPatch)
    float attStep_ = 1.0f, relStep_ = 1.0f;
    float fx_ = 0.0f;           // the Repeater FX curve, 0..1, while it runs
    float res_ = 0.0f, dTime_ = 0.5f;

    // effects
    Svf svf_[2];
    float cutNow_ = -1.0f;
    float crushHold_[2] = {0.0f, 0.0f};
    uint32_t crushCount_ = 0;
    float* dl_ = nullptr;
    float* dr_ = nullptr;
    uint32_t dLen_ = 0, dPos_ = 0;
    float dTimeNow_ = 0.0f, dSendNow_ = 0.0f, rSendNow_ = 0.0f, crushMixNow_ = 0.0f;
    OnePole dampL_, dampR_;
    Reverb rev_;
    bool revOk_ = false;
    bool killing_ = false;      // KILL TAILS: zeroing the delay lines
    uint32_t killPos_ = 0;
    uint32_t quietFrames_ = 0;  // frames since the output last made a sound
    float rSizeNow_ = -1.0f, rDampNow_ = -1.0f;

    // UI -> render
    Event ring_[kRing];
    std::atomic<uint32_t> head_{0}, tail_{0};
    std::atomic<const Sample*> retired_{nullptr};

    // render -> UI
    GrainVis gvis_[kVisRing];
    std::atomic<uint32_t> gHead_{0}, gTail_{0};
    RepeatVis rvis_[kVisRing];
    std::atomic<uint32_t> rHead_{0}, rTail_{0};
    std::atomic<int> active_{0};

    // REC
    int16_t* rec_ = nullptr;
    uint32_t recLen_ = 0;   // frames
    std::atomic<uint32_t> recHead_{0}, recTail_{0};
    std::atomic<bool> recOn_{false}, recOverrun_{false};
};

} // namespace grain
