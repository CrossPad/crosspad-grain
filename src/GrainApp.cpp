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
#include "GrainFeed.hpp"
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
#include "crosspad-gui/twin/app_feed.h"
#include "crosspad-gui/twin/place.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lvgl.h"

#include <algorithm>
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

/// This screen shows another CrossPad: nothing is played, recorded or written.
bool following() { return crosspad_gui::app_feed::following(); }
void sayPopup(const char* label, const char* value);
void askMain();

/// The popups of what happened here by itself; a view gets the CrossPad's.
void popup(const char* label, const char* value)
{
    if (following()) return;
    cp_grain_popup(label, value);
    sayPopup(label, value);
}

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
        popup("NOT LOADED", "ENGINE BUSY");
        return;
    }
    s_engineOld = s_sample;
    s_sample = smp;
    std::snprintf(s_samplePath, sizeof s_samplePath, "%s", file ? file : "");
    cp_grain_set_sample(smp->name, smp->durMs, smp->overview);
    sayPopup("LOADED", smp->name);
}

/// A new sample starts untrimmed; the saved one, and the one the screen is built
/// over again, keep the trim and the slices they had.
void keepSlices(const grain_patch_t& from)
{
    if (!s_sample || from.trim_e <= from.trim_s || from.trim_e > s_sample->durMs) return;
    s_patch.trim_s = from.trim_s;
    s_patch.trim_e = from.trim_e;
    std::memcpy(s_patch.bounds, from.bounds, sizeof s_patch.bounds);
    s_engine.setPatch(s_patch);
}

grain_patch_t s_keep;               // the saved patch, until its sample is read
char s_keepPath[160] = "";

/* A WAV read off the card on a thread of its own; poll() takes the result. */
enum class LoadState : uint8_t { Idle, Running, Done };
std::atomic<LoadState> s_load{LoadState::Idle};
char s_loadPath[160];
grain::Sample* s_loaded = nullptr;
std::string s_loadErr;

void loadTask(void*)
{
    s_loaded = grain::sampleLoadWav(s_loadPath, s_loadErr);
    s_load.store(LoadState::Done, std::memory_order_release);
    vTaskDelete(nullptr);
}

bool loadBusy() { return s_load.load() != LoadState::Idle || s_engineOld != nullptr; }

constexpr uint32_t kTaskStack = 6144;    // stdio + FATFS
constexpr UBaseType_t kTaskPriority = 5;

void startLoad(const char* file)
{
    if (following()) return;     // the CrossPad says what its sample looks like
    if (loadBusy()) {
        popup("BUSY", "STILL LOADING");
        return;
    }
    std::snprintf(s_loadPath, sizeof s_loadPath, "%s", file);
    s_loaded = nullptr;
    s_loadErr.clear();
    s_load.store(LoadState::Running);
    if (xTaskCreate(loadTask, "grain_load", kTaskStack, nullptr, kTaskPriority, nullptr) != pdPASS) {
        s_load.store(LoadState::Idle);
        popup("NOT LOADED", "NO MEMORY");
    } else {
        const char* b = std::strrchr(file, '/');
        popup("LOADING", b ? b + 1 : file);
    }
}

/* ── LOAD: the file explorer over the screen ──────────────────────────── */

lv_obj_t* s_root = nullptr;
lv_group_t* s_group = nullptr;
lv_obj_t* s_confirm = nullptr;          // the way back to the main firmware, asked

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
    if (!t || following()) return;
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

/* A computer that comes while the explorer is up gets to the same folder by
 * the app's place (twin/place.h); everything else it is told. */
lv_obj_t* s_browser = nullptr;
void openBrowser();

void browserPlace(crosspad_gui::Place& p)
{
    const crosspad_gui::FileExplorerPlace files(p);
    if (p.arrived()) files.show(p, openBrowser);
}

void browserGone(lv_event_t*)
{
    s_browser = nullptr;
    crosspad_gui::Place::clear(browserPlace);
}

void openBrowser()
{
    if (!s_root || s_browser) return;
    file_explorer_set_preview_callback(explorerPreview);
    s_browser = lv_CreateFileExplorer(s_root, FILTER_AUDIO, "/", explorerDone, nullptr);
    if (!s_browser) {
        popup("LOAD", "BROWSER ALREADY OPEN");
        return;
    }
    lv_obj_add_event_cb(s_browser, browserGone, LV_EVENT_DELETE, nullptr);
    crosspad_gui::Place::set(browserPlace);
}

void enLoad(void*)
{
    if (!s_root) return;
    if (loadBusy()) {
        popup("BUSY", "STILL LOADING");
        return;
    }
    openBrowser();
}

/* ── REC IN: a take through the sample tools, then loaded ─────────────── */

enum class RecInState : uint8_t { Idle, Recording, Stopping };
RecInState s_recIn = RecInState::Idle;
uint32_t s_recInAt = 0, s_recInMs = 0;

void enRecIn(uint32_t ms, void*)
{
    crosspad::ISampleTools* t = tools();
    if (following()) return;
    if (!t) { popup("REC IN", "NO INPUT ON THIS BOARD"); return; }
    if (s_recIn != RecInState::Idle || loadBusy()) { popup("REC IN", "BUSY"); return; }
    if (!t->selectInput(t->input()) || !t->startRecording()) {
        t->releaseInput();
        popup("REC IN", "IS THE CARD IN?");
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
        popup("REC IN FAILED", st.error.empty() ? "THE TAKE DID NOT END" : st.error.c_str());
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

void record()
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
        return;
    }
    bool ok = true;
    for (;;) {
        const uint32_t got = s_engine.readRecording(buf.get(), kChunk);
        if (got) {
            if (!wav.write(buf.get(), got)) { ok = false; break; }
            continue;
        }
        if (s_rec.load() == RecState::Stopping) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    s_engine.setRecording(false);
    wav.close();
    s_recSaved.store(ok);
    s_rec.store(ok ? RecState::Idle : RecState::Failed);
}

void recTask(void*)
{
    record();
    vTaskDelete(nullptr);
}

void enRec(bool on, void*)
{
    if (following()) return;
    if (!on) {
        RecState r = RecState::Running;
        if (s_rec.compare_exchange_strong(r, RecState::Stopping)) popup("SAVING", "REC");
        return;
    }
    if (s_rec.load() != RecState::Idle) {
        cp_grain_set_rec(false);
        popup("REC", "STILL SAVING THE LAST ONE");
        return;
    }
    s_recRate = s_engine.sampleRate() ? s_engine.sampleRate() : 44100;
    s_recSaved.store(false);
    s_rec.store(RecState::Running);
    s_engine.setRecording(true);
    if (xTaskCreate(recTask, "grain_rec", kTaskStack, nullptr, kTaskPriority, nullptr) != pdPASS) {
        s_engine.setRecording(false);
        s_rec.store(RecState::Idle);
        cp_grain_set_rec(false);
        popup("NOT RECORDING", "NO MEMORY");
    }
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
    if (following()) return;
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
    if (following()) return;
    grain::Event ev{grain::Cmd::NoteOn};
    ev.key = (int8_t)key;
    ev.slice = (int8_t)slice;
    ev.semis = (int8_t)semis;
    ev.vel = vel;
    s_engine.post(ev);
}
void enNoteOff(int key, void*)
{
    if (following()) return;
    grain::Event ev{grain::Cmd::NoteOff};
    ev.key = (int8_t)key;
    s_engine.post(ev);
}
void enNoteCut(int key, int slice, int semis, float vel, void*)
{
    if (following()) return;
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
    if (following()) return;
    grain::Event ev{grain::Cmd::Freeze};
    ev.semis = on ? 1 : 0;
    s_engine.post(ev);
}
void enKill(void*) { s_engine.post(grain::Event{grain::Cmd::KillTails}); }

/* ── A computer that shows this CrossPad (GrainFeed.hpp) ─────────────── */

constexpr const char* kFeedApp = "Grain";
constexpr uint32_t kStateMs = 100;      // at most 10 states a second
constexpr uint32_t kMovingMs = 33;      // ... and 30 of what moves
constexpr uint32_t kAgainMs = 2000;     // said again: whatever set the two apart is over then


struct Sender {
    uint32_t session = 0, stateAt = 0, movingAt = 0, againAt = 0;
    uint8_t state[grain_feed::kMaxState] = {};
    size_t stateLen = 0;
    int8_t wave[grain::kOverviewCols * 2] = {};
    uint16_t fragA = 0, fragB = 0;
    bool waveOwed = true, stateOwed = true, fragOwed = true;
    uint8_t count = 0;
    grain_feed::Moving moving;
    uint32_t gAt[grain_feed::kMostGrains] = {}, rAt[grain_feed::kMostRepeats] = {};
    uint8_t msg[grain_feed::kWaveBytes + 8];
};
std::unique_ptr<Sender> s_send;         // only while a computer follows

void sayPopup(const char* label, const char* value)
{
    if (!crosspad_gui::app_feed::wanted()) return;
    uint8_t m[grain_feed::kMaxPopup];
    crosspad_gui::app_feed::send(kFeedApp, m, grain_feed::encodePopup(label, value, m));
}

/// The newest of a message's grains and steps are kept.
template <class T, int N>
void push(T (&list)[N], uint32_t (&at)[N], uint8_t& n, const T& v)
{
    if (n == N) {
        std::memmove(list, list + 1, sizeof(T) * (N - 1));
        std::memmove(at, at + 1, sizeof(uint32_t) * (N - 1));
        --n;
    }
    list[n] = v;
    at[n++] = lv_tick_get();
}

void feedOut()
{
    namespace app_feed = crosspad_gui::app_feed;
    if (!app_feed::wanted()) { s_send.reset(); return; }
    if (!s_send) s_send.reset(new (std::nothrow) Sender);
    if (!s_send) return;
    Sender& s = *s_send;
    const uint32_t now = lv_tick_get();
    const bool newcomer = s.session != app_feed::session();
    if (newcomer || now - s.againAt >= kAgainMs) {
        s.againAt = now;
        s.waveOwed = s.stateOwed = s.fragOwed = true;
        s.session = app_feed::session();
    }

    grain_feed::State st;
    cp_grain_state(st);
    if (s_confirm) st.flags |= grain_feed::kConfirm;
    if (s_browser) st.flags |= grain_feed::kBrowser;
    uint8_t bytes[grain_feed::kMaxState];
    const size_t n = grain_feed::encodeState(st, cp_grain_param_range, bytes);
    if (n != s.stateLen || std::memcmp(bytes, s.state, n) != 0) s.stateOwed = true;
    if (s.stateOwed && (newcomer || now - s.stateAt >= kStateMs) && app_feed::send(kFeedApp, bytes, n)) {
        std::memcpy(s.state, bytes, n);
        s.stateLen = n;
        s.stateAt = now;
        s.stateOwed = false;
    }

    const int8_t* wave = cp_grain_wave();
    if (std::memcmp(wave, s.wave, sizeof s.wave) != 0) s.waveOwed = true;
    if (s.waveOwed && app_feed::send(kFeedApp, s.msg, grain_feed::encodeWave(wave, s.msg))) {
        std::memcpy(s.wave, wave, sizeof s.wave);
        s.waveOwed = false;
    }

    uint16_t a = 0, b = 0;
    if (const int8_t* frag = cp_grain_frag(a, b)) {
        if (a != s.fragA || b != s.fragB) s.fragOwed = true;
        if (s.fragOwed && app_feed::send(kFeedApp, s.msg, grain_feed::encodeFrag(a, b, frag, s.msg))) {
            s.fragA = a;
            s.fragB = b;
            s.fragOwed = false;
        }
    }

    const uint8_t count = (uint8_t)std::min(s_engine.activeGrains(), 32);
    if ((s.moving.ng || s.moving.nr || count != s.count) && now - s.movingAt >= kMovingMs) {
        s.moving.count = count;
        for (int i = 0; i < s.moving.ng; ++i) s.moving.grains[i].age = (uint8_t)std::min<uint32_t>(now - s.gAt[i], 255);
        for (int i = 0; i < s.moving.nr; ++i) s.moving.repeats[i].age = (uint8_t)std::min<uint32_t>(now - s.rAt[i], 255);
        uint8_t m[grain_feed::kMaxMoving];
        if (app_feed::send(kFeedApp, m, grain_feed::encodeMoving(s.moving, m))) s.count = count;
        s.moving.ng = s.moving.nr = 0;      // a queue that is full loses them: they are gone in a moment
        s.movingAt = now;
    }
}

#ifndef ESP_PLATFORM
/// app_feed::Receiver, on the computer.
void feedIn(const uint8_t* d, size_t n, uint32_t tick)
{
    if (n < 2 || !s_root) return;
    if (d[0] == grain_feed::kState) {
        grain_feed::State st;
        if (!grain_feed::decodeState(d, n, cp_grain_param_range, st)) return;
        cp_grain_show_state(st, tick);
        const bool confirm = st.flags & grain_feed::kConfirm;
        if (confirm && !s_confirm) askMain();
        else if (!confirm && s_confirm) ui_modal_confirm_dismiss(s_confirm, false);
        // Before this returns: a place there is keeps the replay following it.
        if ((st.flags & grain_feed::kBrowser) && !s_browser) crosspad_gui::Place::set(browserPlace);
        else if (!(st.flags & grain_feed::kBrowser) && !s_browser) crosspad_gui::Place::clear(browserPlace);
    } else if (d[0] == grain_feed::kWave) {
        int8_t wave[grain::kOverviewCols * 2];
        if (grain_feed::decodeWave(d, n, wave)) cp_grain_show_wave(wave);
    } else if (d[0] == grain_feed::kFrag) {
        uint16_t a, b;
        int8_t mm[grain::kOverviewCols * 2];
        if (grain_feed::decodeFrag(d, n, a, b, mm)) cp_grain_show_frag(a, b, mm);
    } else if (d[0] == grain_feed::kMoving) {
        grain_feed::Moving m;
        if (grain_feed::decodeMoving(d, n, m)) cp_grain_show_moving(m, tick);
    } else if (d[0] == grain_feed::kPopup) {
        char label[grain_feed::kPopLabel + 1], value[grain_feed::kPopValue + 1];
        if (grain_feed::decodePopup(d, n, label, value)) cp_grain_popup(label, value);
    }
}
#endif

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
    const bool view = following();       // what moves there comes from the CrossPad
    grain::GrainVis g;
    while (s_engine.popGrain(g)) {
        if (view) continue;
        cp_grain_on_grain(g.xMs, g.wMs, g.durMs, g.pitch, g.pad);
        if (s_send) push(s_send->moving.grains, s_send->gAt, s_send->moving.ng,
                         grain_feed::Grain{g.xMs, g.wMs, std::max<uint16_t>(g.durMs, 1), g.pitch, g.pad, 0});
    }
    grain::RepeatVis r;
    while (s_engine.popRepeat(r)) {
        if (view) continue;
        cp_grain_on_repeat(r.n, r.key, r.durMs, r.skipped);
        if (s_send) push(s_send->moving.repeats, s_send->rAt, s_send->moving.nr,
                         grain_feed::Repeat{r.n, r.key, std::max<uint16_t>(r.durMs, 1), (uint8_t)r.skipped, 0});
    }
    if (!view) cp_grain_set_count(s_engine.activeGrains());

    if (const grain::Sample* old = s_engine.retired()) {
        if (old == s_engineOld) s_engineOld = nullptr;
        delete old;
    }
    if (s_load.load(std::memory_order_acquire) == LoadState::Done && !s_engineOld) {
        s_load.store(LoadState::Idle);
        if (s_loaded) {
            useSample(s_loaded, s_loadPath);
            if (s_keepPath[0] && !std::strcmp(s_keepPath, s_loadPath)) keepSlices(s_keep);
        } else popup("NOT LOADED", s_loadErr.c_str());
        s_keepPath[0] = '\0';
        s_loaded = nullptr;
    }
    pollRecIn();

    const RecState rs = s_rec.load();
    if (rs == RecState::Failed) {
        cp_grain_set_rec(false);
        popup("NOT SAVED", "IS THE CARD IN?");
        s_rec.store(RecState::Idle);
    } else if (rs == RecState::Idle && s_recSaved.exchange(false)) {
        popup("SAVED", s_recName);
    }

    if (s_clickPending && lv_tick_elaps(s_clickAt) >= kDoubleClickMs) {
        s_clickPending = false;
        cp_grain_encoder_click();
    }
    feedOut();
    if (view) return;           // a view writes nothing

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

void confirmGone(lv_event_t* e)
{
    if (lv_event_get_target(e) == s_confirm) s_confirm = nullptr;
}

void leaveToMain(bool yes, void*)
{
    if (!yes || following()) return;
    enRec(false, nullptr);
    if (stateChanged()) saveState();
    s_engine.post(grain::Event{grain::Cmd::AllOff});
    if (!crosspad_gui::fwViewService().flowSwitchAndRestart(true))
        popup("NO MAIN FIRMWARE", "IN THE OTHER SLOT");
}

void askMain()
{
    s_confirm = ui_modal_confirm("Main firmware", "Leave GRAIN and restart into the main firmware?", "Restart", "Cancel",
                                 leaveToMain, nullptr, nullptr);
    if (s_confirm) lv_obj_add_event_cb(s_confirm, confirmGone, LV_EVENT_DELETE, nullptr);
}

/// The power button's back: GRAIN has no levels of its own, so it offers the
/// way back to the main firmware.
bool onPowerBack(void*)
{
    askMain();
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
        restore = !following() && loadState(saved);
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
        if (restore) {
            if (saved.sample[0]) {
                s_keep = saved.patch;
                std::memcpy(s_keepPath, saved.sample, sizeof s_keepPath);
                startLoad(saved.sample);
            } else {
                keepSlices(saved.patch);
            }
        }
        if (!s_engineOk) popup("LOW MEMORY", "NO DELAY / REC");
    } else if (s_sample) {
        const grain_patch_t before = s_patch;
        cp_grain_set_sample(s_sample->name, s_sample->durMs, s_sample->overview);
        keepSlices(before);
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
#ifndef ESP_PLATFORM
    if (following()) crosspad_gui::app_feed::setReceiver(feedIn);
#endif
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
    s_send.reset();
    crosspad_gui::Place::clear(browserPlace);
#ifndef ESP_PLATFORM
    crosspad_gui::app_feed::setReceiver(nullptr);
#endif
    s_clickPending = false;
    cp_grain_forget();
    if (root) lv_obj_delete_async(root);
}

} // namespace

REGISTER_APP_PL(Grain, nullptr, crosspad_gui::resolveAppIcon("grain.png"), lv_CreateGrain, lv_DestroyGrain, nullptr,
                nullptr, nullptr, 0, kPadLogicName)
