// SPDX-License-Identifier: GPL-3.0-or-later
// CrossPad GRAIN -- the patch's defaults and the eight Repeater presets, as
// "LVGL PROTO/lvgl_grain/cp_grain.c" has them.
#include "GrainModel.hpp"

#include <cstring>

const char *const GRAIN_PRESET_NAMES[8] = {"STUTTER", "RISE", "SHRINK", "ECHO", "GLITCH", "SCAN", "ARP", "DROP"};
const float GRAIN_RATE_BEATS[7] = {1, .5f, 1 / 3.f, .25f, 1 / 6.f, .125f, .0625f};
const uint8_t GRAIN_STEP_BARS[4] = {2, 3, 4, 8};

namespace {
/* RATE RAMP REPS ORDER STEP GATE PROB SCANREP SHAPE SCALE CS0 CS1 CP0 CP1 CF0 CF1 CV0 CV1 */
const int16_t PRESETS[8][18] = {
    {3, 0, 8, 0, 1, 55, 100, 0, 0, 0, 80, 80, 0, 0, 10, 10, 100, 100}, {3, 35, 16, 0, 1, 70, 100, 0, 0, 1, 120, 20, 0, 12, 0, 70, 80, 100},
    {3, 0, 12, 0, 1, 90, 100, 0, 1, 0, 220, 8, 0, 0, 0, 30, 100, 85},  {1, 0, 8, 0, 1, 50, 100, 0, 1, 0, 140, 140, 0, 0, 20, 95, 100, 15},
    {5, -30, 16, 4, 1, 60, 70, 20, 2, 0, 35, 10, 0, -12, 0, 50, 100, 70}, {3, 0, 33, 0, 2, 80, 100, 25, 0, 0, 90, 90, 0, 0, 20, 40, 90, 90},
    {4, 0, 33, 3, 1, 65, 100, 0, 2, 3, 70, 70, 0, 7, 10, 40, 100, 80}, {1, 80, 16, 0, 1, 75, 100, 0, 0, 0, 150, 40, 0, -24, 0, 80, 100, 40},
};
static_assert(GP_C_VOL1 - GP_RATE + 1 == 18, "the preset block is RATE..C_VOL1");
} // namespace

void grain_apply_preset(grain_patch_t *p, int k)
{
    if (k >= 0 && k < 8) std::memcpy(&p->v[GP_RATE], PRESETS[k], sizeof PRESETS[k]);
}

void grain_patch_default(grain_patch_t *p)
{
    std::memset(p, 0, sizeof *p);
    int16_t *v = p->v;
    v[GP_POS] = 20; v[GP_SIZE] = 120; v[GP_DENS] = 24; v[GP_SPRAY] = 15; v[GP_SPREAD] = 40; v[GP_ATT] = 40; v[GP_REL] = 600;
    v[GP_RON] = 1; grain_apply_preset(p, 1);
    v[GP_CUT] = 85; v[GP_RES] = 15; v[GP_BITS] = 16; v[GP_CRATE] = 1; v[GP_DTIME] = 1; v[GP_DFB] = 45; v[GP_PING] = 1;
    v[GP_DSEND] = 25; v[GP_RSIZE] = 60; v[GP_RDAMP] = 40; v[GP_RSEND] = 30; v[GP_TG] = 0x0C; v[GP_BPM] = 120;
}
