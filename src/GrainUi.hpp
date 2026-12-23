// SPDX-License-Identifier: GPL-3.0-or-later
/* CrossPad GRAIN — granular synth + Repeater. LVGL v9 UI, from "LVGL PROTO/lvgl_grain/cp_grain.h",
 * 1:1 with "CrossPad GRAIN.html".
 * Full screen 320 x 240, own mint top bar.
 *   Top bar   y 0   h 30   BPM · LATCH · GRAINS n/32 · REC
 *   Source    y 34  h 22   sample name · slice mode · FREEZE · SLICE / KEYS
 *   Body      y 58  .. 168 (SAMPLE | GRAIN | REPEAT | FX)
 *   Actions   y 172 h 30   4 context buttons
 *   Tabs      y 206 h 30
 * Waveform, grain cloud and Repeater bars are single objects drawn in LV_EVENT_DRAW_MAIN.
 * Encoder: turn = selected value, hold + turn = BPM (SAMPLE: slice edge), click = LATCH, double click = FREEZE.
 * Fonts: Montserrat 10 / 14 / 18.
 * Every call is on the LVGL thread: the glue (GrainApp.cpp) drains the engine's rings there. */
#pragma once
#include "lvgl.h"
#include "GrainModel.hpp"
#include "GrainFeed.hpp"
#include <stdbool.h>
#include <stdint.h>

typedef enum { GT_SAMPLE, GT_GRAIN, GT_REPEAT, GT_FX } grain_tab_t;

typedef struct {
    /* key = pad 0..15. slice = 0..15 (EQ8: 0..7). semis = pitch offset (KEYS mode). Order of note_on = order for the Repeater. */
    void (*note_on)(int key, int slice, int semis, float vel, void *u);
    void (*note_off)(int key, void *u);              /* engine keeps the stream alive while freeze is on */
    /* LATCH FREE: a note that cuts every other at once (a short fade) and starts the Repeater over */
    void (*note_cut)(int key, int slice, int semis, float vel, void *u);
    void (*all_off)(void *u);
    void (*params)(const grain_patch_t *p, void *u); /* any value changed: copy what the DSP needs */
    /* optional: zero-cross snapping and AUTO (onset) slicing. Fill bounds (n+1 values), return true. */
    bool (*slice)(uint8_t mode, uint16_t s, uint16_t e, uint16_t *bounds, void *u);
    /* min/max peaks of [a,b) ms, cols pairs of int8 (-127..127) */
    void (*peaks)(uint16_t a, uint16_t b, int cols, int8_t *minmax, void *u);
    void (*freeze)(bool on, void *u);
    void (*kill_tails)(void *u);
    void (*load)(void *u);                           /* open the file browser, then cp_grain_set_sample() */
    void (*rec_in)(uint32_t ms, void *u);            /* record input, then cp_grain_set_sample() */
    void (*rec)(bool on, void *u);                   /* WAV of the output to /REC/ */
    void *user;
} cp_grain_engine_t;

lv_obj_t *cp_grain_create(lv_obj_t *parent, grain_patch_t *patch);
/* The screen is gone: its timers stopped, every object forgotten. */
void cp_grain_forget(void);
/* A short message in the popup (the glue's: a load that failed, a take saved). */
void cp_grain_popup(const char *label, const char *value);
void cp_grain_set_engine(const cp_grain_engine_t *e);
void cp_grain_set_tab(grain_tab_t t);

/* From the engine. minmax312 = 312 min/max pairs of the whole sample. */
void cp_grain_set_sample(const char *name, uint16_t dur_ms, const int8_t *minmax312);
/* x/w in ms inside the sample, pitch in semitones. */
void cp_grain_on_grain(uint16_t x_ms, uint16_t w_ms, uint16_t dur_ms, int8_t pitch, uint8_t slice);
void cp_grain_on_repeat(uint8_t n, uint8_t key, uint16_t dur_ms, bool skipped);
void cp_grain_set_count(int active);   /* 0..32 */
/* The REC button's state, for a take the glue ended on its own (the card failed). */
void cp_grain_set_rec(bool on);

/* Hardware. Pad 0 = bottom left. */
void cp_grain_pad(int idx, bool down, float vel);
uint32_t cp_grain_pad_color(int idx);  /* 0xRRGGBB, ~30 fps */
void cp_grain_encoder(int delta, bool held);
void cp_grain_encoder_click(void);     /* LATCH: OFF -> LATCH -> FOLLOW -> FREE */
void cp_grain_encoder_double(void);    /* FREEZE */

/* For a computer that shows this CrossPad (GrainFeed.hpp): what the screen has, and the same taken over there.
 * tick = when it was sent, in this side's lv_tick_get(). */
void cp_grain_param_range(int k, int &mn, int &mx);
void cp_grain_state(grain_feed::State &s);              /* all but the dialog and browser flags */
void cp_grain_show_state(const grain_feed::State &s, uint32_t tick);
const int8_t *cp_grain_wave(void);
void cp_grain_show_wave(const int8_t *mm);
/* The GRAIN view's fragment, when it has been drawn; null else. */
const int8_t *cp_grain_frag(uint16_t &a, uint16_t &b);
void cp_grain_show_frag(uint16_t a, uint16_t b, const int8_t *mm);
void cp_grain_show_moving(const grain_feed::Moving &m, uint32_t tick);
