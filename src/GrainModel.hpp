// SPDX-License-Identifier: GPL-3.0-or-later
// CrossPad GRAIN -- the patch: every value the screen edits and the engine
// plays, from "LVGL PROTO/lvgl_grain/cp_grain.h". Plain C++, no LVGL: the
// engine and the host tests include it, the UI writes it.
#pragma once

#include <cstdint>

typedef enum {
    /* grain */
    GP_POS, GP_SIZE, GP_DENS, GP_SPRAY, GP_SCAN, GP_PITCH, GP_REV, GP_SPREAD, GP_FINE, GP_PRND, GP_ATT, GP_REL, GP_WIN,
    /* repeater (GP_RATE..GP_C_VOL1 is the preset block) */
    GP_RON, GP_RATE, GP_RAMP, GP_REPS, GP_ORDER, GP_STEP, GP_GATE, GP_PROB, GP_SCANREP, GP_SHAPE, GP_SCALE,
    GP_C_SIZE0, GP_C_SIZE1, GP_C_PITCH0, GP_C_PITCH1, GP_C_FX0, GP_C_FX1, GP_C_VOL0, GP_C_VOL1,
    /* fx */
    GP_FTYPE, GP_CUT, GP_RES, GP_BITS, GP_CRATE, GP_CMIX, GP_DTIME, GP_DFB, GP_PING, GP_DSEND, GP_RSIZE, GP_RDAMP, GP_RSEND,
    GP_TG,      /* bit 0 cutoff, 1 crush, 2 delay, 3 reverb: what the FX curve drives */
    GP_BPM,
    GP_COUNT
} grain_param_t;

/* STEP 1..16 = x1..x16 (repeats per key), 17..20 = BAR 2 / 3 / 4 / 8 (a key every that many bars) */
#define GRAIN_STEP_X_MAX 16
#define GRAIN_STEP_MAX (GRAIN_STEP_X_MAX + 4)
/* enum values: RATE 0..6 = 1/4 1/8 1/8T 1/16 1/16T 1/32 1/64 · ORDER PLAYED UP DOWN UPDOWN RANDOM · SHAPE LIN EXP STEP
 * SCALE CHR MIN MAJ PENTA · WIN HANN TRI SOFT PERC · FTYPE LP BP HP · DTIME 1/16 1/8 1/8. 1/4 · REPS 33 = infinite */
typedef enum { GS_EQ16, GS_EQ8, GS_AUTO } grain_slice_mode_t;

typedef struct {
    int16_t v[GP_COUNT];
    uint16_t trim_s, trim_e;        /* ms, sample start / end; slices are cut between them */
    uint8_t mode;                   /* grain_slice_mode_t */
    uint16_t bounds[17];            /* ms, slice edges (9 used in EQ8) */
} grain_patch_t;

void grain_patch_default(grain_patch_t *p);
void grain_apply_preset(grain_patch_t *p, int preset);   /* 0..7 STUTTER RISE SHRINK ECHO GLITCH SCAN ARP DROP */
extern const char *const GRAIN_PRESET_NAMES[8];
/* Beats per Repeater step, by GP_RATE. */
extern const float GRAIN_RATE_BEATS[7];
/* Bars per key for STEP 17..20. */
extern const uint8_t GRAIN_STEP_BARS[4];
