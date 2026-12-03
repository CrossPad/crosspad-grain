// SPDX-License-Identifier: GPL-3.0-or-later
/**
 * @file GrainApp.cpp
 * @brief CrossPad GRAIN -- the one app of the grain firmware kit: the UI
 *        (GrainUi, the prototype's screen) wired to the engine and the board.
 *
 * The engine (grains, Repeater, effects) is an IAudioNode in the platform's
 * audio module: it runs on the render core, takes the patch over a seqlock
 * and the pads' notes through its ring. This file is everything around it:
 * pads, the encoder, the pad LEDs, the sample (the demo made at start, a WAV
 * picked in the file explorer, a take REC IN records through the sample
 * tools), REC of the output to /REC on the card, the patch and the sample's
 * path kept on the card, and the way back to the main firmware (the power
 * button's back).
 */

#if __has_include("pc_stubs/PcApp.hpp")
  #include "pc_stubs/PcApp.hpp"
#else
  #include "crosspad-gui/app/App.hpp"
#endif

#include "GrainEngine.hpp"
#include "GrainSample.hpp"
#include "GrainUi.hpp"

#include "crosspad/app/AppRegistrar.hpp"
#include "crosspad/audio/IAudioModule.hpp"
#include "crosspad/audio/IAudioNode.hpp"
#include "crosspad/audio/WavWriter.hpp"
#include "crosspad/pad/IPadLogicHandler.hpp"
#include "crosspad/pad/PadManager.hpp"
#include "crosspad/platform/IFileSystem.hpp"
#include "crosspad/platform/PlatformServices.hpp"
#include "crosspad/sampletools/ISampleTools.hpp"
#include "crosspad-gui/components/app_icon.h"
#include "crosspad-gui/components/file_explorer.h"
#include "crosspad-gui/components/power_gesture.h"
#include "crosspad-gui/components/ui_modal.h"
#include "crosspad-gui/fw/IFwViewService.h"
#include "crosspad-gui/platform/IGuiPlatform.h"

#include "lvgl.h"

#include <pthread.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

namespace {

constexpr const char* kPadLogicName = "Grain";
constexpr uint32_t kPollMs = 15;          // the engine's grains and steps to the screen
constexpr uint32_t kLedMs = 33;           // ~30 fps on the pads
constexpr uint32_t kAutosaveMs = 10000;   // the patch on the card, 10 s after the last change
constexpr uint32_t kDoubleClickMs = 300;  // a second click within this is FREEZE
constexpr uint32_t kMaxRate = 48000;
constexpr const char* kStateDir = "/crosspad/grain";
constexpr const char* kStateFile = "/crosspad/grain/state.bin";
constexpr const char* kRecDir = "/REC";
constexpr uint32_t kStateMagic = 0x314E5247u;   // "GRN1"

grain::Engine s_engine;
bool s_engineOk = false;
grain_patch_t s_patch;
grain_patch_t s_savedPatch;
char s_samplePath[160] = "";        // the current sample's file, "" for the demo
char s_savedPath[160] = "";
grain::Sample* s_sample = nullptr;          // what the screen and the slicer read
const grain::Sample* s_engineOld = nullptr; // swapped out, until the render lets go

std::string path(const char* cardPath) { return crosspad_gui::getGuiPlatform().storagePath(cardPath); }

/* ── The engine in the audio module ──────────────────────────────────── */

class GrainNode final : public crosspad::IAudioNode {
public:
    const char* name() const override { return "Grain"; }
    bool isGenerator() const override { return true; }
    void onPrepare(uint32_t maxFrames, uint32_t sampleRate) override { s_engine.prepare((float)sampleRate, maxFrames); }
    void mix(float* out, uint32_t frames) override { s_engine.render(out, frames); }
    bool lastMixSilent() const override { return s_engine.silent(); }
};
GrainNode s_node;
bool s_nodeAdded = false;

/* ── The sample: the engine takes it, the screen draws it ─────────────── */

/// The engine plays @p smp from its next block; the old one is freed once
/// the render has let go of it (poll()).
void useSample(grain::Sample* smp, const char* file)
{
    grain::Event ev{grain::Cmd::SetSample};
    ev.sample = smp;
    if (!s_engine.post(ev)) {
        delete smp;
        cp_grain_popup("NOT LOADED", "ENGINE BUSY");
        return;
    }
    s_engineOld = s_sample;
    s_sample = smp;
    std::snprintf(s_samplePath, sizeof s_samplePath, "%s", file ? file : "");
    cp_grain_set_sample(smp->name, smp->durMs, smp->overview);
}

/* A WAV read off the card on a thread of its own; poll() takes the result. */
enum class LoadState : uint8_t { Idle, Running, Done };
std::atomic<LoadState> s_load{LoadState::Idle};
char s_loadPath[160];
grain::Sample* s_loaded = nullptr;
std::string s_loadErr;

void* loadThread(void*)
{
    s_loaded = grain::sampleLoadWav(s_loadPath, s_loadErr);
    s_load.store(LoadState::Done, std::memory_order_release);
    return nullptr;
}

bool loadBusy() { return s_load.load() != LoadState::Idle || s_engineOld != nullptr; }

void startLoad(const char* file)
{
    if (loadBusy()) {
        cp_grain_popup("BUSY", "STILL LOADING");
        return;
    }
    std::snprintf(s_loadPath, sizeof s_loadPath, "%s", file);
    s_loaded = nullptr;
    s_loadErr.clear();
    s_load.store(LoadState::Running);
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 6144);   // stdio + FATFS
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_t t;
    if (pthread_create(&t, &attr, loadThread, nullptr) != 0) {
        s_load.store(LoadState::Idle);
        cp_grain_popup("NOT LOADED", "NO MEMORY");
    } else {
        const char* b = std::strrchr(file, '/');
        cp_grain_popup("LOADING", b ? b + 1 : file);
    }
    pthread_attr_destroy(&attr);
}

/* ── LOAD: the file explorer over the screen ──────────────────────────── */

lv_obj_t* s_root = nullptr;
lv_group_t* s_group = nullptr;

lv_indev_t* navEncoder() { return crosspad_gui::getGuiPlatform().getNavigationEncoder(); }
crosspad::ISampleTools* tools() { return crosspad::getPlatformServices().sampleTools; }

/* Audition while browsing: the file the highlight rests on (the explorer
 * debounces the encoder) or the one tapped, streamed off the card by the
 * sample tools on the mixer's "Preview" channel; no path when it closes. The
 * platform's own callback plays through the sampler engine, which this kit
 * does not have. */
void explorerPreview(const char* file)
{
    crosspad::ISampleTools* t = tools();
    if (!t) return;
    if (!file) {
        t->stopPreview();
        return;
    }
    t->preview(path(file), 0, 0, false);
}

void explorerDone(lv_event_t* e)
{
    lv_obj_t* btn = static_cast<lv_obj_t*>(lv_event_get_target(e));
    lv_obj_delete_async(lv_obj_get_parent(btn));   // its DELETE gives the encoder back
    const crosspad_gui::FileItem f = GetCurrentFile();
    if (f.path.empty() || f.isFolder) return;
    startLoad(path(f.path.c_str()).c_str());
}

void enLoad(void*)
{
    if (!s_root) return;
    if (loadBusy()) {
        cp_grain_popup("BUSY", "STILL LOADING");
        return;
    }
    file_explorer_set_preview_callback(explorerPreview);
    if (!lv_CreateFileExplorer(s_root, FILTER_AUDIO, "/", explorerDone, nullptr))
        cp_grain_popup("LOAD", "BROWSER ALREADY OPEN");
}

/* ── REC IN: a take through the sample tools, then loaded ─────────────── */

enum class RecInState : uint8_t { Idle, Recording, Stopping };
RecInState s_recIn = RecInState::Idle;
uint32_t s_recInAt = 0, s_recInMs = 0;

void enRecIn(uint32_t ms, void*)
{
    crosspad::ISampleTools* t = tools();
    if (!t) { cp_grain_popup("REC IN", "NO INPUT ON THIS BOARD"); return; }
    if (s_recIn != RecInState::Idle || loadBusy()) { cp_grain_popup("REC IN", "BUSY"); return; }
    if (!t->selectInput(t->input()) || !t->startRecording()) {
        t->releaseInput();
        cp_grain_popup("REC IN", "IS THE CARD IN?");
        return;
    }
    s_recIn = RecInState::Recording;
    s_recInAt = lv_tick_get();
    s_recInMs = ms;
}

void pollRecIn()
{
    crosspad::ISampleTools* t = tools();
    if (s_recIn == RecInState::Idle || !t) return;
    if (s_recIn == RecInState::Recording) {
        if (lv_tick_elaps(s_recInAt) < s_recInMs) return;
        t->stopRecording();
        s_recIn = RecInState::Stopping;
        s_recInAt = lv_tick_get();
        return;
    }
    const crosspad::RecStatus st = t->recStatus();
    if (st.recording && lv_tick_elaps(s_recInAt) < 5000) return;
    s_recIn = RecInState::Idle;
    t->releaseInput();
    if (st.recording || !st.error.empty() || st.file.empty()) {
        cp_grain_popup("REC IN FAILED", st.error.empty() ? "THE TAKE DID NOT END" : st.error.c_str());
        return;
    }
    startLoad(st.file.c_str());
}

/* ── REC: a thread drains the engine's ring into a WAV on the card ───── */

enum class RecState : uint8_t { Idle, Running, Stopping, Failed };
std::atomic<RecState> s_rec{RecState::Idle};
std::atomic<bool> s_recSaved{false};
char s_recName[48] = "";
uint32_t s_recRate = 44100;

void* recThread(void*)
{
    crosspad::IFileSystem* fs = crosspad::getPlatformServices().fileSystem;
    const std::string dir = path(kRecDir);
    if (fs) fs->makeDir(dir.c_str());
    char file[96] = "";
    for (int i = 1; i < 1000; ++i) {
        std::snprintf(file, sizeof file, "%s/GRAIN_%03d.wav", dir.c_str(), i);
        if (!fs || fs->stat(file, nullptr) == crosspad::FsStat::Missing) {
            std::snprintf(s_recName, sizeof s_recName, "REC/GRAIN_%03d.wav", i);
            break;
        }
    }
    crosspad::WavWriter wav;
    constexpr uint32_t kChunk = 2048;
    std::unique_ptr<int16_t[]> buf(new (std::nothrow) int16_t[kChunk * 2]);
    if (!buf || !wav.open(file, s_recRate, 2)) {
        s_engine.setRecording(false);
        s_rec.store(RecState::Failed);
        return nullptr;
    }
    bool ok = true;
    for (;;) {
        const uint32_t got = s_engine.readRecording(buf.get(), kChunk);
        if (got) {
            if (!wav.write(buf.get(), got)) { ok = false; break; }
            continue;
        }
        if (s_rec.load() == RecState::Stopping) break;
        usleep(20000);
    }
    s_engine.setRecording(false);
    wav.close();
    s_recSaved.store(ok);
    s_rec.store(ok ? RecState::Idle : RecState::Failed);
    return nullptr;
}

void enRec(bool on, void*)
{
    if (!on) {
        RecState r = RecState::Running;
        if (s_rec.compare_exchange_strong(r, RecState::Stopping)) cp_grain_popup("SAVING", "REC");
        return;
    }
    if (s_rec.load() != RecState::Idle) {
        cp_grain_set_rec(false);
        cp_grain_popup("REC", "STILL SAVING THE LAST ONE");
        return;
    }
    s_recRate = s_engine.sampleRate() ? s_engine.sampleRate() : 44100;
    s_recSaved.store(false);
    s_rec.store(RecState::Running);
    s_engine.setRecording(true);
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 6144);   // stdio + FATFS
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_t t;
    if (pthread_create(&t, &attr, recThread, nullptr) != 0) {
        s_engine.setRecording(false);
        s_rec.store(RecState::Idle);
        cp_grain_set_rec(false);
        cp_grain_popup("NOT RECORDING", "NO MEMORY");
    }
    pthread_attr_destroy(&attr);
}

/* ── The patch and the sample's path on the card ──────────────────────── */

struct SavedState {
    uint32_t magic;
    uint32_t size;
    grain_patch_t patch;
    char sample[160];
};

void saveState()
{
    crosspad::IFileSystem* fs = crosspad::getPlatformServices().fileSystem;
    if (fs) fs->makeDir(path(kStateDir).c_str());
    SavedState st{};
    st.magic = kStateMagic;
    st.size = sizeof st;
    st.patch = s_patch;
    std::snprintf(st.sample, sizeof st.sample, "%s", s_samplePath);
    FILE* f = std::fopen(path(kStateFile).c_str(), "wb");
    if (!f) return;
    const bool ok = std::fwrite(&st, sizeof st, 1, f) == 1;
    std::fclose(f);
    if (ok) {
        s_savedPatch = s_patch;
        std::memcpy(s_savedPath, s_samplePath, sizeof s_savedPath);
    }
}

bool stateChanged()
{
    return std::memcmp(&s_savedPatch, &s_patch, sizeof s_patch) != 0 || std::strcmp(s_savedPath, s_samplePath) != 0;
}

/// The patch and the sample last saved; false when there is none.
bool loadState(SavedState& st)
{
    FILE* f = std::fopen(path(kStateFile).c_str(), "rb");
    if (!f) return false;
    const bool ok = std::fread(&st, sizeof st, 1, f) == 1 && st.magic == kStateMagic && st.size == sizeof st;
    std::fclose(f);
    st.sample[sizeof st.sample - 1] = '\0';
    return ok;
}

/* ── The UI's engine side ─────────────────────────────────────────────── */

void enNoteOn(int key, int slice, int semis, float vel, void*)
{
    grain::Event ev{grain::Cmd::NoteOn};
    ev.key = (int8_t)key;
    ev.slice = (int8_t)slice;
    ev.semis = (int8_t)semis;
    ev.vel = vel;
    s_engine.post(ev);
}
void enNoteOff(int key, void*)
{
    grain::Event ev{grain::Cmd::NoteOff};
    ev.key = (int8_t)key;
    s_engine.post(ev);
}
void enNoteCut(int key, int slice, int semis, float vel, void*)
{
    grain::Event ev{grain::Cmd::NoteOn};
    ev.key = (int8_t)key;
    ev.slice = (int8_t)slice;
    ev.semis = (int8_t)semis;
    ev.vel = vel;
    ev.cut = true;
    s_engine.post(ev);
}
void enAllOff(void*) { s_engine.post(grain::Event{grain::Cmd::AllOff}); }
void enParams(const grain_patch_t* p, void*) { s_engine.setPatch(*p); }
bool enSlice(uint8_t mode, uint16_t s, uint16_t e, uint16_t* bounds, void*)
{
    return s_sample && grain::sampleSlice(*s_sample, mode, s, e, bounds);
}
void enPeaks(uint16_t a, uint16_t b, int cols, int8_t* mm, void*)
{
    if (s_sample) grain::samplePeaks(*s_sample, a, b, cols, mm);
    else std::memset(mm, 0, (size_t)cols * 2);
}
void enFreeze(bool on, void*)
{
    grain::Event ev{grain::Cmd::Freeze};
    ev.semis = on ? 1 : 0;
    s_engine.post(ev);
}
void enKill(void*) { s_engine.post(grain::Event{grain::Cmd::KillTails}); }

/* ── Pads (their own task: posted to the LVGL thread) ─────────────────── */

class GrainPadLogic : public crosspad::IPadLogicHandler {
public:
    void onActivate(crosspad::PadManager&) override {}
    void onDeactivate(crosspad::PadManager& pm) override
    {
        for (uint8_t i = 0; i < 16; ++i) pm.setPadColor(i, crosspad::RgbColor(0, 0, 0));
    }
    void onPadPress(crosspad::PadManager&, uint8_t pad, uint8_t vel) override { postPad(pad, true, vel); }
    void onPadRelease(crosspad::PadManager&, uint8_t pad) override { postPad(pad, false, 0); }
    void onPadPressure(crosspad::PadManager&, uint8_t, uint8_t) override {}
    bool buttonsOnly() const override { return true; }

private:
    static void postPad(uint8_t pad, bool down, uint8_t vel)
    {
        const uintptr_t v = (uintptr_t)pad | (down ? 0x100u : 0u) | ((uintptr_t)(vel & 0x7F) << 9);
        crosspad_gui::getGuiPlatform().postToGui(
            [](void* p) {
                const uintptr_t x = (uintptr_t)p;
                const int vel = (int)((x >> 9) & 0x7F);
                cp_grain_pad((int)(x & 0xFF), (x & 0x100u) != 0, (vel ? vel : 100) / 127.0f);
            },
            (void*)v);
    }
};
std::shared_ptr<GrainPadLogic> s_padLogic;

/* ── The screen ──────────────────────────────────────────────────────── */

lv_timer_t* s_poll = nullptr;
lv_timer_t* s_leds = nullptr;
lv_group_t* s_prevGroup = nullptr;
lv_obj_t* s_input = nullptr;
uint32_t s_backToken = 0;
uint32_t s_padColor[16];
uint32_t s_changedAt = 0;
grain_patch_t s_seenPatch;
bool s_encDown = false, s_encTurned = false;
bool s_clickPending = false;
uint32_t s_clickAt = 0;

/// The engine's grains and steps to the screen, the sample loader, REC IN,
/// REC and the autosave.
void poll(lv_timer_t*)
{
    grain::GrainVis g;
    while (s_engine.popGrain(g)) cp_grain_on_grain(g.xMs, g.wMs, g.durMs, g.pitch, g.pad);
    grain::RepeatVis r;
    while (s_engine.popRepeat(r)) cp_grain_on_repeat(r.n, r.key, r.durMs, r.skipped);
    cp_grain_set_count(s_engine.activeGrains());

    if (const grain::Sample* old = s_engine.retired()) {
        if (old == s_engineOld) s_engineOld = nullptr;
        delete old;
    }
    if (s_load.load(std::memory_order_acquire) == LoadState::Done && !s_engineOld) {
        s_load.store(LoadState::Idle);
        if (s_loaded) useSample(s_loaded, s_loadPath);
        else cp_grain_popup("NOT LOADED", s_loadErr.c_str());
        s_loaded = nullptr;
    }
    pollRecIn();

    const RecState rs = s_rec.load();
    if (rs == RecState::Failed) {
        cp_grain_set_rec(false);
        cp_grain_popup("NOT SAVED", "IS THE CARD IN?");
        s_rec.store(RecState::Idle);
    } else if (rs == RecState::Idle && s_recSaved.exchange(false)) {
        cp_grain_popup("SAVED", s_recName);
    }

    if (s_clickPending && lv_tick_elaps(s_clickAt) >= kDoubleClickMs) {
        s_clickPending = false;
        cp_grain_encoder_click();
    }

    /* Autosave: 10 s after the patch or the sample last changed. */
    const uint32_t now = lv_tick_get();
    if (std::memcmp(&s_seenPatch, &s_patch, sizeof s_patch) != 0) {
        s_seenPatch = s_patch;
        s_changedAt = now | 1;
    } else if (std::strcmp(s_savedPath, s_samplePath) != 0 && !s_changedAt) {
        s_changedAt = now | 1;
    } else if (s_changedAt && now - s_changedAt > kAutosaveMs) {
        s_changedAt = 0;
        if (stateChanged()) saveState();
    }
}

void paintLeds(lv_timer_t*)
{
    crosspad::PadManager& pm = crosspad::getPadManager();
    for (uint8_t i = 0; i < 16; ++i) {
        const uint32_t c = cp_grain_pad_color(i);
        if (c == s_padColor[i]) continue;
        s_padColor[i] = c;
        pm.setPadColor(i, crosspad::RgbColor((uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c));
    }
}

/* The encoder (the prototype's): a turn changes the selected value, a turn
 * with the knob held the BPM (on SAMPLE the slice edge), a click LATCH, a
 * double click FREEZE. One LVGL object in edit mode, so a turn is a key. */
void onEncoder(lv_event_t* e)
{
    const lv_event_code_t c = lv_event_get_code(e);
    if (c == LV_EVENT_PRESSED) {
        s_encDown = true;
        s_encTurned = false;
        return;
    }
    if (c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) {
        if (s_encDown && !s_encTurned && c == LV_EVENT_RELEASED) {
            if (s_clickPending && lv_tick_elaps(s_clickAt) < kDoubleClickMs) {
                s_clickPending = false;
                cp_grain_encoder_double();
            } else {
                s_clickPending = true;
                s_clickAt = lv_tick_get();
            }
        }
        s_encDown = false;
        if (s_group) lv_group_set_editing(s_group, true);
        return;
    }
    if (c != LV_EVENT_KEY) return;
    const uint32_t k = lv_event_get_key(e);
    if (k != LV_KEY_LEFT && k != LV_KEY_RIGHT && k != LV_KEY_ENTER) return;
    lv_event_stop_processing(e);
    if (k == LV_KEY_ENTER) return;   // the click is RELEASED's
    if (s_encDown) s_encTurned = true;
    cp_grain_encoder(k == LV_KEY_RIGHT ? 1 : -1, s_encDown);
}

void leaveToMain(bool yes, void*)
{
    if (!yes) return;
    enRec(false, nullptr);
    if (stateChanged()) saveState();
    s_engine.post(grain::Event{grain::Cmd::AllOff});
    if (!crosspad_gui::fwViewService().flowSwitchAndRestart(true))
        cp_grain_popup("NO MAIN FIRMWARE", "IN THE OTHER SLOT");
}

/// The power button's back: GRAIN has no levels of its own, so it offers the
/// way back to the main firmware.
bool onPowerBack(void*)
{
    ui_modal_confirm("Main firmware", "Leave GRAIN and restart into the main firmware?", "Restart", "Cancel",
                     leaveToMain, nullptr, nullptr);
    return true;
}

lv_obj_t* lv_CreateGrain(lv_obj_t* parent, App* app)
{
    (void)app;
    static bool started = false;
    SavedState saved{};
    bool restore = false;
    if (!started) {
        s_engineOk = s_engine.init(kMaxRate);
        grain_patch_default(&s_patch);
        restore = loadState(saved);
        if (restore) {
            s_patch = saved.patch;
            s_savedPatch = s_patch;
            std::memcpy(s_savedPath, saved.sample, sizeof s_savedPath);
        } else {
            s_savedPatch = s_patch;
        }
        s_seenPatch = s_patch;
    }
    if (!s_nodeAdded) {
        crosspad::getAudioModule().addNode(&s_node);
        s_nodeAdded = true;
    }

    static const cp_grain_engine_t eng = {enNoteOn, enNoteOff, enNoteCut, enAllOff, enParams, enSlice, enPeaks,
                                          enFreeze, enKill,    enLoad,    enRecIn,  enRec,    nullptr};
    lv_obj_t* root = cp_grain_create(parent, &s_patch);
    s_root = root;
    cp_grain_set_engine(&eng);

    if (!started) {
        started = true;
        /* The demo first, so the pads play at once; the saved sample, when
         * there is one, replaces it as soon as the card has given it up. */
        const uint32_t rate = crosspad::getAudioModule().getConfig().sampleRate;
        if (grain::Sample* demo = grain::sampleDemo(rate ? rate : 44100)) useSample(demo, nullptr);
        if (restore && saved.sample[0]) startLoad(saved.sample);
        if (!s_engineOk) cp_grain_popup("LOW MEMORY", "NO DELAY / REC");
    } else if (s_sample) {
        cp_grain_set_sample(s_sample->name, s_sample->durMs, s_sample->overview);
    }

    s_input = lv_obj_create(root);
    lv_obj_remove_style_all(s_input);
    lv_obj_set_size(s_input, 1, 1);
    s_group = lv_group_create();
    lv_group_add_obj(s_group, s_input);
    lv_obj_add_event_cb(s_input, onEncoder, static_cast<lv_event_code_t>(LV_EVENT_KEY | LV_EVENT_PREPROCESS), nullptr);
    lv_obj_add_event_cb(s_input, onEncoder, LV_EVENT_PRESSED, nullptr);
    lv_obj_add_event_cb(s_input, onEncoder, LV_EVENT_RELEASED, nullptr);
    lv_obj_add_event_cb(s_input, onEncoder, LV_EVENT_PRESS_LOST, nullptr);
    if (lv_indev_t* nav = navEncoder()) {
        s_prevGroup = lv_indev_get_group(nav);
        lv_indev_set_group(nav, s_group);
    }
    lv_group_focus_obj(s_input);
    lv_group_set_editing(s_group, true);
    s_backToken = crosspad_gui::ui_back_push(onPowerBack, nullptr);

    if (!s_padLogic) {
        s_padLogic = std::make_shared<GrainPadLogic>();
        crosspad::getPadManager().registerPadLogic(kPadLogicName, s_padLogic);
    }
    for (auto& c : s_padColor) c = 0xFFFFFFFFu;
    s_poll = lv_timer_create(poll, kPollMs, nullptr);
    s_leds = lv_timer_create(paintLeds, kLedMs, nullptr);
    return root;
}

void lv_DestroyGrain(lv_obj_t* root)
{
    if (s_poll) lv_timer_delete(s_poll);
    if (s_leds) lv_timer_delete(s_leds);
    s_poll = s_leds = nullptr;
    enRec(false, nullptr);
    s_engine.post(grain::Event{grain::Cmd::AllOff});
    if (stateChanged()) saveState();
    crosspad_gui::ui_back_remove(s_backToken);
    s_backToken = 0;
    if (lv_indev_t* nav = navEncoder()) lv_indev_restore_group(nav, s_prevGroup);
    if (s_group) {
        lv_group_delete(s_group);
        s_group = nullptr;
    }
    s_input = nullptr;
    s_root = nullptr;
    s_clickPending = false;
    cp_grain_forget();
    if (root) lv_obj_delete_async(root);
}

} // namespace

REGISTER_APP_PL(Grain, nullptr, crosspad_gui::resolveAppIcon("grain.png"), lv_CreateGrain, lv_DestroyGrain, nullptr,
                nullptr, nullptr, 0, kPadLogicName)
