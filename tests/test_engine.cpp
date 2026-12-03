// SPDX-License-Identifier: GPL-3.0-or-later
// Host test of the GRAIN engine: the demo sample sliced, played as grain
// streams and through every Repeater preset, frozen, the tails killed, the
// sample swapped, a take written back and read as a WAV. No device, no LVGL:
//   c++ -std=c++17 -O2 -I../src -I<core>/include ../src/GrainModel.cpp \
//       ../src/GrainSample.cpp ../src/GrainEngine.cpp <core>/src/audio/WavLayout.cpp \
//       test_engine.cpp -o test_engine && ./test_engine [out.wav]
// Exit 0 = passed. With a path, the session is written there to listen to.
#include "GrainEngine.hpp"
#include "GrainSample.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

int failures = 0;
void check(bool ok, const char* what)
{
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++failures;
}

struct Stats {
    float peak = 0.0f;
    double rms = 0.0;
    bool finite = true;
    int maxGrains = 0;
    int grainsSeen = 0, repeatsSeen = 0, skipped = 0;
};

constexpr uint32_t kSr = 44100, kBlock = 64;

Stats render(grain::Engine& e, std::vector<float>& out, float seconds)
{
    const uint32_t frames = (uint32_t)(seconds * kSr) / kBlock * kBlock;
    const size_t at = out.size();
    out.resize(at + frames * 2, 0.0f);
    Stats s;
    for (uint32_t done = 0; done < frames; done += kBlock) {
        e.render(&out[at + done * 2], kBlock);
        s.maxGrains = std::max(s.maxGrains, e.activeGrains());
        grain::GrainVis g;
        while (e.popGrain(g)) ++s.grainsSeen;
        grain::RepeatVis r;
        while (e.popRepeat(r)) { ++s.repeatsSeen; s.skipped += r.skipped; }
    }
    double sum = 0.0;
    for (size_t i = at; i < out.size(); ++i) {
        const float v = out[i];
        if (!std::isfinite(v)) s.finite = false;
        s.peak = std::max(s.peak, std::fabs(v));
        sum += (double)v * v;
    }
    s.rms = std::sqrt(sum / (double)(out.size() - at));
    return s;
}

void writeWav(const char* path, const std::vector<float>& st, uint32_t sr)
{
    FILE* f = std::fopen(path, "wb");
    if (!f) return;
    const uint32_t n = (uint32_t)st.size(), bytes = n * 2;
    auto u32 = [f](uint32_t v) { std::fwrite(&v, 4, 1, f); };
    auto u16 = [f](uint16_t v) { std::fwrite(&v, 2, 1, f); };
    std::fwrite("RIFF", 1, 4, f); u32(36 + bytes); std::fwrite("WAVEfmt ", 1, 8, f);
    u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
    std::fwrite("data", 1, 4, f); u32(bytes);
    for (float v : st) { const int16_t s = (int16_t)std::lround(std::max(-1.0f, std::min(1.0f, v)) * 32767.0f); std::fwrite(&s, 2, 1, f); }
    std::fclose(f);
}

void note(grain::Engine& e, grain::Cmd c, int key, int slice = 0, int semis = 0)
{
    grain::Event ev{c};
    ev.key = (int8_t)key;
    ev.slice = (int8_t)slice;
    ev.semis = (int8_t)semis;
    ev.vel = 0.9f;
    e.post(ev);
}

} // namespace

int main(int argc, char** argv)
{
    static grain::Engine e;
    check(e.init(48000), "init");
    e.prepare((float)kSr, 256);

    grain::Sample* demo = grain::sampleDemo(kSr);
    check(demo && demo->frames == kSr * 4 && demo->durMs == 4000, "demo sample is 4 s");
    if (!demo) return 1;

    grain_patch_t p;
    grain_patch_default(&p);
    p.trim_s = 0;
    p.trim_e = demo->durMs;
    check(grain::sampleSlice(*demo, GS_EQ16, p.trim_s, p.trim_e, p.bounds), "EQ16 slice");
    bool mono = true;
    for (int i = 0; i < 16; ++i) mono &= p.bounds[i] + 20 <= p.bounds[i + 1];
    check(mono && p.bounds[0] == 0 && p.bounds[16] == 4000, "EQ16 edges ascend, ends kept");
    uint16_t ab[17];
    check(grain::sampleSlice(*demo, GS_AUTO, 0, demo->durMs, ab), "AUTO slice");
    int nearNote = 0;   // the demo's notes start every 500 ms
    for (int i = 1; i < 16; ++i) for (int k = 1; k < 8; ++k) nearNote += std::abs((int)ab[i] - k * 500) <= 15;
    std::printf("     AUTO found %d of the 7 note starts\n", nearNote);
    check(nearNote >= 6, "AUTO finds the note onsets");

    grain::Event set{grain::Cmd::SetSample};
    set.sample = demo;
    e.post(set);
    std::vector<float> all;

    /* Streams: Repeater off. */
    p.v[GP_RON] = 0;
    e.setPatch(p);
    note(e, grain::Cmd::NoteOn, 4, 4);
    Stats s = render(e, all, 1.5f);
    check(s.finite && s.rms > 0.01 && s.peak <= 1.0f, "a stream sounds, within full scale");
    check(s.grainsSeen > 24, "grains reported to the screen");
    note(e, grain::Cmd::NoteOn, 9, 9, 0);
    note(e, grain::Cmd::NoteOn, 12, 12, 0);
    p.v[GP_DENS] = 100; p.v[GP_SIZE] = 400;
    e.setPatch(p);
    s = render(e, all, 1.0f);
    check(s.maxGrains <= grain::kMaxGrains && s.maxGrains >= 20, "dense streams reach the voice cap, never past it");
    note(e, grain::Cmd::AllOff, 0);
    s = render(e, all, 1.2f);
    check(e.activeGrains() == 0, "all off: released after RELEASE");

    /* Freeze: a released pad keeps sounding until freeze goes. */
    grain_patch_default(&p);
    p.trim_e = demo->durMs;
    std::memcpy(p.bounds, ab, sizeof ab);
    p.mode = GS_AUTO;
    p.v[GP_RON] = 0;
    e.setPatch(p);
    grain::Event fz{grain::Cmd::Freeze};
    fz.semis = 1;
    e.post(fz);
    note(e, grain::Cmd::NoteOn, 2, 2);
    render(e, all, 0.3f);
    note(e, grain::Cmd::NoteOff, 2);
    s = render(e, all, 1.5f);
    check(s.rms > 0.01 && e.activeGrains() > 0, "freeze holds a released stream");
    fz.semis = 0;
    e.post(fz);
    render(e, all, 1.5f);
    check(e.activeGrains() == 0, "freeze off releases it");

    /* The Repeater, every preset. */
    p.v[GP_RON] = 1;
    for (int k = 0; k < 8; ++k) {
        grain_apply_preset(&p, k);
        e.setPatch(p);
        note(e, grain::Cmd::NoteOn, 5, 5);
        if (k == 6) note(e, grain::Cmd::NoteOn, 7, 7);
        s = render(e, all, 1.6f);
        note(e, grain::Cmd::AllOff, 0);
        render(e, all, 0.2f);
        char what[64];
        std::snprintf(what, sizeof what, "Repeater %s: steps, sound, finite", GRAIN_PRESET_NAMES[k]);
        check(s.finite && s.repeatsSeen >= 3 && s.rms > 0.002 && s.peak <= 1.0f, what);
        if (k == 4) check(s.skipped > 0, "GLITCH's PROB 70 skips steps");
    }
    grain_apply_preset(&p, 0);   // STUTTER: 8 repeats, then nothing
    e.setPatch(p);
    note(e, grain::Cmd::NoteOn, 1, 1);
    s = render(e, all, 2.0f);
    check(s.repeatsSeen == 8, "REPEATS 8 plays eight steps");
    note(e, grain::Cmd::AllOff, 0);

    /* STEP = BAR 2: at 1/16 and 120 BPM a bar is 16 steps, so the key changes after 32. */
    grain_apply_preset(&p, 5);   // SCAN: infinite repeats
    p.v[GP_STEP] = GRAIN_STEP_X_MAX + 1;
    p.v[GP_RATE] = 3; p.v[GP_RAMP] = 0; p.v[GP_PROB] = 100; p.v[GP_ORDER] = 0;
    e.setPatch(p);
    note(e, grain::Cmd::NoteOn, 2, 2);
    note(e, grain::Cmd::NoteOn, 9, 9);
    {
        int keys[80], nk = 0;
        for (int b = 0; b < (int)(8.6f * kSr / kBlock) && nk < 80; ++b) {
            std::vector<float> blk(kBlock * 2, 0.0f);
            e.render(blk.data(), kBlock);
            grain::GrainVis g; while (e.popGrain(g)) {}
            grain::RepeatVis r; while (e.popRepeat(r) && nk < 80) keys[nk++] = r.key;
        }
        bool ok = nk >= 66;
        for (int i = 0; i < std::min(nk, 66); ++i) ok &= keys[i] == (i < 32 ? 2 : i < 64 ? 9 : 2);
        check(ok, "STEP BAR 2: a key every two bars");
    }
    note(e, grain::Cmd::AllOff, 0);
    render(e, all, 0.5f);

    /* FOLLOW: the next pad first, then the old one off -- the Repeater keeps counting. */
    grain_apply_preset(&p, 5);
    e.setPatch(p);
    note(e, grain::Cmd::NoteOn, 4, 4);
    s = render(e, all, 0.6f);
    const int before = s.repeatsSeen;
    note(e, grain::Cmd::NoteOn, 8, 8);
    note(e, grain::Cmd::NoteOff, 4);
    {
        uint8_t firstN = 255, firstKey = 255;
        for (int b = 0; b < (int)(0.3f * kSr / kBlock); ++b) {
            std::vector<float> blk(kBlock * 2, 0.0f);
            e.render(blk.data(), kBlock);
            grain::GrainVis g; while (e.popGrain(g)) {}
            grain::RepeatVis r; while (e.popRepeat(r)) if (firstN == 255) { firstN = r.n; firstKey = r.key; }
        }
        check(firstKey == 8 && firstN >= before, "FOLLOW: the new pad goes on from the step it came in at");
    }

    /* FREE: a cut stops every other key at once and starts the Repeater over. */
    {
        grain::Event cut{grain::Cmd::NoteOn};
        cut.key = 11; cut.slice = 11; cut.vel = 0.9f; cut.cut = true;
        e.post(cut);
        uint8_t firstN = 255, firstKey = 255;
        for (int b = 0; b < (int)(0.3f * kSr / kBlock); ++b) {
            std::vector<float> blk(kBlock * 2, 0.0f);
            e.render(blk.data(), kBlock);
            grain::GrainVis g; while (e.popGrain(g)) {}
            grain::RepeatVis r; while (e.popRepeat(r)) if (firstN == 255) { firstN = r.n; firstKey = r.key; }
        }
        check(firstKey == 11 && firstN == 0, "FREE: the cut pad starts its sequence from step 1, alone");
    }
    note(e, grain::Cmd::AllOff, 0);
    render(e, all, 0.5f);

    /* Kill tails: the delay and reverb are cut. */
    p.v[GP_DSEND] = 100; p.v[GP_DFB] = 90; p.v[GP_RSEND] = 100; p.v[GP_RSIZE] = 100;
    e.setPatch(p);
    note(e, grain::Cmd::NoteOn, 3, 3);
    render(e, all, 0.5f);
    note(e, grain::Cmd::AllOff, 0);
    render(e, all, 0.3f);
    e.post(grain::Event{grain::Cmd::KillTails});
    render(e, all, 0.2f);
    s = render(e, all, 0.3f);
    check(s.rms < 0.002, "KILL TAILS silences the delay and the reverb");

    /* REC: the output into the ring, then a WAV, read back as a sample. */
    e.setRecording(true);
    note(e, grain::Cmd::NoteOn, 6, 6);
    std::vector<float> take;
    render(e, take, 0.5f);
    e.setRecording(false);
    std::vector<int16_t> rec(kSr * 2);
    const uint32_t got = e.readRecording(rec.data(), kSr);
    check(got == (uint32_t)take.size() / 2 && !e.recordingOverrun(), "REC ring holds the take");
    std::vector<float> asFloat(got * 2);
    for (uint32_t i = 0; i < got * 2; ++i) asFloat[i] = rec[i] / 32767.0f;
    writeWav("grain_take.wav", asFloat, kSr);
    std::string err;
    grain::Sample* back = grain::sampleLoadWav("grain_take.wav", err);
    std::remove("grain_take.wav");
    check(back && back->frames == got && back->rate == kSr, "the take loads back as a sample");

    /* Sample swap: the old one is handed back once, the new one plays. */
    if (back) {
        grain::Event sw{grain::Cmd::SetSample};
        sw.sample = back;
        e.post(sw);
        render(e, all, 0.1f);
        const grain::Sample* old = e.retired();
        check(old == demo, "the swapped-out sample is retired");
        check(e.retired() == nullptr, "and only once");
        delete old;
        grain_patch_default(&p);
        p.v[GP_RON] = 0;
        p.trim_e = back->durMs;
        grain::sampleSlice(*back, GS_EQ8, 0, back->durMs, p.bounds);
        p.mode = GS_EQ8;
        e.setPatch(p);
        note(e, grain::Cmd::NoteOn, 0, 0);
        s = render(e, all, 0.5f);
        check(s.rms > 0.005, "the new sample plays");
        note(e, grain::Cmd::AllOff, 0);
    }

    /* Cost: 32 grains, every effect on. */
    grain_patch_default(&p);
    p.v[GP_RON] = 0; p.v[GP_DENS] = 100; p.v[GP_SIZE] = 500; p.v[GP_BITS] = 8; p.v[GP_CRATE] = 4; p.v[GP_CMIX] = 50;
    p.trim_e = back ? back->durMs : 500;
    if (back) grain::sampleSlice(*back, GS_EQ16, 0, back->durMs, p.bounds);
    e.setPatch(p);
    for (int k = 0; k < 4; ++k) note(e, grain::Cmd::NoteOn, k, k);
    std::vector<float> cost;
    const auto t0 = std::chrono::steady_clock::now();
    s = render(e, cost, 10.0f);
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("     10 s with %d grains rendered in %.3f s (%.0fx real time)\n", s.maxGrains, secs, 10.0 / secs);
    check(s.finite, "full load stays finite");

    if (argc > 1) writeWav(argv[1], all, kSr);
    std::printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
