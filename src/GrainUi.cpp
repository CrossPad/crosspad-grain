// SPDX-License-Identifier: GPL-3.0-or-later
/* CrossPad GRAIN — see GrainUi.hpp. Ported from "LVGL PROTO/lvgl_grain/cp_grain.c":
 * the same screens, keys, colours and pad behaviour, built as C++ and driven
 * by the glue (GrainApp.cpp) on the LVGL thread. Changes from the prototype:
 * a drag on the waveform or the fragment view redraws it live and rebuilds the
 * screen on release (a rebuild under the finger ended the drag at once); the
 * views are redrawn while a grain or a step is on screen, not every frame;
 * the sample arrives on the LVGL thread already, so it is applied at once. */
#include "GrainUi.hpp"
#include "crosspad-gui/twin/app_feed.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define C(h) lv_color_hex(h)
#define MINT 0x00FF88
#define LIME 0xC6FF47
#define INK 0x06120C
#define BG 0x16181B
#define PANEL 0x20242A
#define WELL 0x1B1E22
#define TXT 0xE8EAED
#define MUT 0x8A9099
#define DIMT 0x5E646C
#define RED 0xFF5C5C
#define AMB 0xFFC857
#define BLU 0x4EA6D3
#define PUR 0xA77BF0
#define TEAL 0x4FE0B0
#define WW 312
#define NGR 48
#define NREP 16

/* ---------- parameter table */
enum { F_PCT, F_SPCT, F_MS, F_PS, F_ST, F_CT, F_RAW, F_MUL, F_DIV, F_BIT, F_REPS, F_EN, F_STEP };
typedef struct pdef_s { const char *lab; int16_t mn, mx, st; uint8_t f; const char *const *en = nullptr; } pdef_t;
static const char *const E_RATE[] = {"1/4", "1/8", "1/8T", "1/16", "1/16T", "1/32", "1/64"};
static const char *const E_ORD[] = {"PLAYED", "UP", "DOWN", "UPDOWN", "RANDOM"};
static const char *const E_SHP[] = {"LIN", "EXP", "STEP"};
static const char *const E_SCL[] = {"CHR", "MIN", "MAJ", "PENTA"};
static const char *const E_WIN[] = {"HANN", "TRI", "SOFT", "PERC"};
static const char *const E_FT[] = {"LP", "BP", "HP"};
static const char *const E_DT[] = {"1/16", "1/8", "1/8.", "1/4"};
static const char *const E_OO[] = {"OFF", "ON"};
static const char *const E_MODE[] = {"EQ16", "EQ8", "AUTO"};
static const char *const E_LATCH[] = {"OFF", "LATCH", "FOLLOW", "FREE"};
enum { LM_OFF, LM_LATCH, LM_FOLLOW, LM_FREE };
static const pdef_t PD[GP_COUNT] = {
    {"POS", 0, 100, 1, F_PCT}, {"SIZE", 5, 500, 5, F_MS}, {"DENSITY", 1, 100, 1, F_PS},
    {"SPRAY", 0, 100, 2, F_PCT}, {"SCAN", -100, 100, 5, F_SPCT}, {"PITCH", -24, 24, 1, F_ST},
    {"REVERSE", 0, 100, 5, F_PCT}, {"SPREAD", 0, 100, 5, F_PCT}, {"FINE", -50, 50, 1, F_CT},
    {"PITCH RND", 0, 12, 1, F_ST}, {"ATTACK", 0, 2000, 20, F_MS}, {"RELEASE", 0, 5000, 50, F_MS},
    {"WINDOW", 0, 3, 1, F_EN, E_WIN},
    {"REPEAT", 0, 1, 1, F_EN, E_OO}, {"RATE", 0, 6, 1, F_EN, E_RATE}, {"RAMP", -100, 100, 5, F_SPCT},
    {"REPEATS", 1, 33, 1, F_REPS}, {"ORDER", 0, 4, 1, F_EN, E_ORD}, {"STEP", 1, GRAIN_STEP_MAX, 1, F_STEP},
    {"GATE", 10, 100, 5, F_PCT}, {"PROB", 0, 100, 5, F_PCT}, {"SCAN/REP", -100, 100, 5, F_SPCT},
    {"SHAPE", 0, 2, 1, F_EN, E_SHP}, {"SCALE", 0, 3, 1, F_EN, E_SCL},
    {"SIZE", 5, 500, 5, F_RAW}, {"SIZE", 5, 500, 5, F_RAW}, {"PITCH", -24, 24, 1, F_ST},
    {"PITCH", -24, 24, 1, F_ST}, {"FX SEND", 0, 100, 5, F_PCT}, {"FX SEND", 0, 100, 5, F_PCT},
    {"VOLUME", 0, 100, 5, F_PCT}, {"VOLUME", 0, 100, 5, F_PCT},
    {"TYPE", 0, 2, 1, F_EN, E_FT}, {"CUTOFF", 0, 100, 2, F_RAW}, {"RESO", 0, 100, 2, F_RAW},
    {"BITS", 4, 16, 1, F_BIT}, {"RATE", 1, 16, 1, F_DIV}, {"MIX", 0, 100, 5, F_PCT},
    {"TIME", 0, 3, 1, F_EN, E_DT}, {"FEEDBACK", 0, 95, 5, F_PCT}, {"PING-PONG", 0, 1, 1, F_EN, E_OO},
    {"SEND", 0, 100, 5, F_PCT}, {"SIZE", 0, 100, 5, F_RAW}, {"DAMP", 0, 100, 5, F_RAW},
    {"SEND", 0, 100, 5, F_PCT}, {"FX CURVE", 0, 15, 1, F_RAW}, {"BPM", 60, 200, 1, F_RAW},
};
/* ---------- state */
typedef struct { uint32_t t; uint16_t x, w, dur; int8_t pitch; uint8_t pad; } gvis_t;
typedef struct { uint32_t t; uint16_t dur; uint8_t n, key, skip; } rvis_t;
typedef struct { int key, slice, semis; } held_t;
enum { SK_SLICE = -1, SK_TS = -2, SK_TE = -3 };
static struct {
    grain_patch_t *p; cp_grain_engine_t e; bool has_e;
    grain_tab_t tab; bool latch, freeze, keys, rec, gpage, curves; int sel, preset, fxsel, root, lmode;
    int16_t selk[4]; held_t held[16]; int nheld; uint16_t phys; uint32_t rec_t0;
    char name[24]; uint16_t dur; int8_t ov[WW * 2]; int8_t fr[WW * 2]; uint16_t fr_a, fr_b;
    gvis_t gv[NGR]; uint32_t gh; rvis_t rv[NREP]; uint32_t rh; int count; uint32_t vis_until; bool dirty;
} S;
static struct {
    lv_obj_t *root, *bpm, *latch, *gcn, *gcb, *rec, *rec_l, *src, *body, *act, *tabs[4], *cv, *pop, *pop_l, *pop_v, *pop_bar;
    lv_timer_t *pop_t, *anim_t;
    lv_point_precise_t winp[4][22], curp[4][21];
} U;
#define E(fn, ...) do { if (S.has_e && S.e.fn) S.e.fn(__VA_ARGS__, S.e.user); } while (0)
#define E0(fn) do { if (S.has_e && S.e.fn) S.e.fn(S.e.user); } while (0)
#define V(k) (S.p->v[k])

static int clampi(int v, int a, int b) { return v < a ? a : v > b ? b : v; }
static float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
static uint32_t lerpc(uint32_t a, uint32_t b, float u) {
    int r = (a >> 16 & 255) + (int)(((int)(b >> 16 & 255) - (int)(a >> 16 & 255)) * u), g = (a >> 8 & 255) + (int)(((int)(b >> 8 & 255) - (int)(a >> 8 & 255)) * u), c = (a & 255) + (int)(((int)(b & 255) - (int)(a & 255)) * u);
    return (uint32_t)r << 16 | (uint32_t)g << 8 | (uint32_t)c;
}
static uint32_t scol(int i) { static const uint32_t R[4] = {TEAL, BLU, PUR, AMB}; float f = i / 15.f * 3; int a = f >= 2 ? 2 : (int)f; return lerpc(R[a], R[a + 1], f - a); }
static uint32_t dimc(uint32_t c, int d) { return ((c >> 16 & 255) / d) << 16 | ((c >> 8 & 255) / d) << 8 | (c & 255) / d; }
static int nslices(void) { return S.p->mode == GS_EQ8 ? 8 : 16; }
static int region_of(int pad) { return S.p->mode == GS_EQ8 ? pad / 2 : pad; }
static void region(int pad, uint16_t *a, uint16_t *b) { int i = region_of(pad); *a = S.p->bounds[i]; *b = S.p->bounds[i + 1]; }
static void refresh(void);
static bool following(void) { return crosspad_gui::app_feed::following(); }
static void send(void) { if (S.has_e && S.e.params) S.e.params(S.p, S.e.user); }

static void fmt(int k, char *o, size_t n) {
    int v = V(k); const pdef_t *d = &PD[k];
    switch (d->f) {
    case F_PCT: snprintf(o, n, "%d%%", v); break; case F_SPCT: snprintf(o, n, "%+d%%", v); break;
    case F_MS: if (v >= 1000) snprintf(o, n, "%d.%d s", v / 1000, v % 1000 / 100); else snprintf(o, n, "%d ms", v); break;
    case F_PS: snprintf(o, n, "%d/s", v); break; case F_ST: snprintf(o, n, v ? "%+d st" : "0 st", v); break;
    case F_CT: snprintf(o, n, "%+d c", v); break;
    case F_STEP: if (v <= GRAIN_STEP_X_MAX) snprintf(o, n, "x%d", v); else snprintf(o, n, "BAR %d", GRAIN_STEP_BARS[v - GRAIN_STEP_X_MAX - 1]); break; case F_MUL: snprintf(o, n, "x%d", v); break; case F_DIV: snprintf(o, n, "/%d", v); break;
    case F_BIT: snprintf(o, n, "%d bit", v); break; case F_REPS: snprintf(o, n, v >= 33 ? "inf" : "%d", v); break;
    case F_EN: snprintf(o, n, "%s", d->en[v]); break; default: snprintf(o, n, "%d", v);
    }
}
static int pct(int k) { const pdef_t *d = &PD[k]; return (V(k) - d->mn) * 100 / (d->mx - d->mn ? d->mx - d->mn : 1); }

/* ---------- slicing */
static void reslice(void) {
    grain_patch_t *p = S.p; if (!S.dur) return;
    if (p->trim_e <= p->trim_s || p->trim_e > S.dur) { p->trim_s = 0; p->trim_e = S.dur; }
    int n = nslices();
    if (!(S.has_e && S.e.slice && S.e.slice(p->mode, p->trim_s, p->trim_e, p->bounds, S.e.user)))
        for (int i = 0; i <= n; i++) p->bounds[i] = p->trim_s + (uint32_t)(p->trim_e - p->trim_s) * i / n;
    S.fr_a = S.fr_b = 0; send();
}

/* ---------- small helpers */
static lv_obj_t *box(lv_obj_t *p, int x, int y, int w, int h, int r, uint32_t c) {
    lv_obj_t *o = lv_obj_create(p); lv_obj_remove_style_all(o); lv_obj_set_pos(o, x, y); lv_obj_set_size(o, w, h);
    lv_obj_set_style_radius(o, r, 0); lv_obj_set_style_bg_color(o, C(c), 0); lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_remove_flag(o, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE)); return o;
}
static lv_obj_t *lbl(lv_obj_t *p, const lv_font_t *f, uint32_t c, const char *t) {
    lv_obj_t *l = lv_label_create(p); lv_obj_set_style_text_font(l, f, 0); lv_obj_set_style_text_color(l, C(c), 0); if (t) lv_label_set_text(l, t); return l;
}
static lv_obj_t *btn(lv_obj_t *p, int x, int y, int w, int h, uint32_t c, lv_event_cb_t cb, intptr_t ud) {
    lv_obj_t *b = box(p, x, y, w, h, 5, c); lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(b, C(c == PANEL ? 0x2B3038 : c), LV_STATE_PRESSED); if (cb) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, (void *)ud); return b;
}
static void selb(lv_obj_t *o, bool on) { lv_obj_set_style_border_width(o, on ? 2 : 0, 0); lv_obj_set_style_border_color(o, C(LIME), 0); }
static void d_rect(lv_layer_t *L, int x1, int y1, int x2, int y2, int r, uint32_t c, lv_opa_t o) {
    lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d); d.bg_color = C(c); d.bg_opa = o; d.radius = r; lv_area_t a = {x1, y1, x2, y2}; lv_draw_rect(L, &d, &a);
}
static void d_border(lv_layer_t *L, int x1, int y1, int x2, int y2, int r, uint32_t c, int w) {
    lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d); d.bg_opa = 0; d.border_color = C(c); d.border_width = w; d.border_opa = LV_OPA_COVER; d.radius = r;
    lv_area_t a = {x1, y1, x2, y2}; lv_draw_rect(L, &d, &a);
}
static void d_text(lv_layer_t *L, int x1, int y1, int x2, const char *t, uint32_t c, lv_text_align_t al) {
    lv_draw_label_dsc_t d; lv_draw_label_dsc_init(&d); d.color = C(c); d.font = &lv_font_montserrat_10; d.text = t; d.text_local = 1; d.align = al;
    lv_area_t a = {x1, y1, x2, y1 + 12}; lv_draw_label(L, &d, &a);
}
static void local_pt(lv_event_t *e, lv_point_t *p) { lv_indev_get_point(lv_indev_active(), p); lv_area_t a; lv_obj_get_coords((lv_obj_t *)lv_event_get_target(e), &a); p->x -= a.x1; p->y -= a.y1; }

/* ---------- popup */
static void pop_hide(lv_timer_t *t) { (void)t; lv_obj_add_flag(U.pop, LV_OBJ_FLAG_HIDDEN); U.pop_t = NULL; }
static void pop(const char *l, const char *v, int p) {
    lv_label_set_text(U.pop_l, l); lv_label_set_text(U.pop_v, v); lv_bar_set_value(U.pop_bar, clampi(p, 0, 100), LV_ANIM_OFF);
    lv_obj_remove_flag(U.pop, LV_OBJ_FLAG_HIDDEN); lv_obj_move_foreground(U.pop);
    if (U.pop_t) lv_timer_reset(U.pop_t); else { U.pop_t = lv_timer_create(pop_hide, 900, NULL); lv_timer_set_repeat_count(U.pop_t, 1); }
}
static void pop_param(int k) {
    char lab[24], v[16]; fmt(k, v, sizeof v);
    if (k >= GP_C_SIZE0 && k <= GP_C_VOL1) snprintf(lab, sizeof lab, "%s %s", PD[k].lab, (k - GP_C_SIZE0) & 1 ? "END" : "START"); else snprintf(lab, sizeof lab, "%s", PD[k].lab);
    pop(lab, v, pct(k));
}

/* ---------- draw: SAMPLE waveform */
static bool grain_live(const gvis_t *g, uint32_t now) { return g->t && now - g->t < g->dur; }
static void wave_draw(lv_event_t *e) {
    lv_layer_t *L = lv_event_get_layer(e); lv_area_t a; lv_obj_get_coords((lv_obj_t *)lv_event_get_target(e), &a); int H = 82, X = a.x1, Y = a.y1;
    d_rect(L, X, Y, X + WW - 1, Y + H - 1, 6, WELL, LV_OPA_COVER); if (!S.dur) return;
    grain_patch_t *p = S.p; int ns = nslices(), sr = region_of(S.sel), i = 0;
    for (int x = 0; x < WW; x++) {
        uint32_t t = (uint32_t)(x * 2 + 1) * S.dur / (WW * 2); bool out = t < p->bounds[0] || t > p->bounds[ns];
        while (i < ns - 1 && t >= p->bounds[i + 1]) i++;
        int y1 = Y + H / 2 + 5 - S.ov[x * 2 + 1] * (H / 2 - 12) / 127, y2 = Y + H / 2 + 5 - S.ov[x * 2] * (H / 2 - 12) / 127;
        d_rect(L, X + x, y1, X + x, y2 > y1 ? y2 : y1, 0, out ? 0x3A3F46 : scol(p->mode == GS_EQ8 ? i * 2 : i), out ? 128 : i == sr ? 255 : 102);
    }
    for (int k = 0; k < ns; k++) {
        int x0 = X + p->bounds[k] * WW / S.dur, x1 = X + p->bounds[k + 1] * WW / S.dur;
        if (k) d_rect(L, x0, Y, x0, Y + H - 1, 0, 0x0E0F11, LV_OPA_COVER);
        if (x1 - x0 > 11) { char n[4]; snprintf(n, sizeof n, "%d", k + 1); d_text(L, x0, Y + 1, x1, n, k == sr ? TXT : DIMT, LV_TEXT_ALIGN_CENTER); }
        if (k == sr) d_border(L, x0, Y, x1, Y + H - 1, 4, LIME, 2);
    }
    for (int h = 0; h < 2; h++) {
        uint16_t t = h ? p->bounds[ns] : p->bounds[0]; int x = X + clampi(t * WW / S.dur, 1, WW - 2); bool on = S.selk[GT_SAMPLE] == (h ? SK_TE : SK_TS);
        uint32_t c = on ? LIME : 0xC3C8CE; d_rect(L, x - 1, Y, x, Y + H - 1, 0, c, LV_OPA_COVER);
        int fx = h ? x - 12 : x; d_rect(L, fx, Y + H - 14, fx + 11, Y + H - 3, 2, c, LV_OPA_COVER); d_text(L, fx, Y + H - 14, fx + 12, h ? "E" : "S", INK, LV_TEXT_ALIGN_CENTER);
    }
    uint32_t now = lv_tick_get();
    for (int g = 0; g < NGR; g++) { const gvis_t *v = &S.gv[g]; if (!grain_live(v, now)) continue;
        int x = X + v->x * WW / S.dur, w = v->w * WW / S.dur; if (w < 2) w = 2; int y = clampi(Y + H / 2 + 3 - v->pitch * 7 / 10, Y + 14, Y + H - 6);
        lv_opa_t o = (lv_opa_t)(230 * sinf(3.14159f * (now - v->t) / v->dur)); d_rect(L, x, y, x + w, y + 2, 1, 0xFFFFFF, o); }
}
/* ---------- draw: GRAIN fragment */
static void frag_draw(lv_event_t *e) {
    lv_layer_t *L = lv_event_get_layer(e); lv_area_t a; lv_obj_get_coords((lv_obj_t *)lv_event_get_target(e), &a); int H = 42, X = a.x1, Y = a.y1;
    d_rect(L, X, Y, X + WW - 1, Y + H - 1, 6, WELL, LV_OPA_COVER); if (!S.dur) return;
    uint16_t ra, rb; region(S.sel, &ra, &rb);
    if (!following() && (ra != S.fr_a || rb != S.fr_b)) { S.fr_a = ra; S.fr_b = rb; if (S.has_e && S.e.peaks) S.e.peaks(ra, rb, WW, S.fr, S.e.user); else memset(S.fr, 0, sizeof S.fr); }
    uint32_t col = scol(S.sel);
    for (int x = 0; x < WW; x++) { int y1 = Y + H / 2 - S.fr[x * 2 + 1] * (H / 2 - 4) / 127, y2 = Y + H / 2 - S.fr[x * 2] * (H / 2 - 4) / 127; d_rect(L, X + x, y1, X + x, y2 > y1 ? y2 : y1, 0, col, 140); }
    int px = X + V(GP_POS) * WW / 100, sp = V(GP_SPRAY) * WW / 200;
    d_rect(L, clampi(px - sp, X, X + WW - 1), Y, clampi(px + sp, X, X + WW - 1), Y + H - 1, 0, LIME, 36);
    d_rect(L, px - 1, Y, px, Y + H - 1, 0, LIME, LV_OPA_COVER);
    bool r = V(GP_POS) > 80; d_text(L, r ? px - 34 : px + 4, Y + 1, r ? px - 4 : px + 34, "POS", LIME, r ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_LEFT);
    uint32_t now = lv_tick_get(); int span = rb > ra ? rb - ra : 1;
    for (int g = 0; g < NGR; g++) { const gvis_t *v = &S.gv[g]; if (!grain_live(v, now) || region_of(v->pad) != region_of(S.sel)) continue;
        int x = X + ((int)v->x - ra) * WW / span, w = clampi(v->w * WW / span, 2, WW / 4), y = clampi(Y + H / 2 - 2 - v->pitch * 6 / 10, Y + 3, Y + H - 7);
        d_rect(L, x, y, x + w, y + 3, 2, 0xFFFFFF, (lv_opa_t)(230 * sinf(3.14159f * (now - v->t) / v->dur))); }
}
/* ---------- draw: Repeater bars */
static float shape(float p) { int s = V(GP_SHAPE); return s == 1 ? powf(p, 2.2f) : s == 2 ? roundf(p * 3) / 3 : p; }
static void rep_draw(lv_event_t *e) {
    lv_layer_t *L = lv_event_get_layer(e); lv_area_t a; lv_obj_get_coords((lv_obj_t *)lv_event_get_target(e), &a); int H = 42, X = a.x1, Y = a.y1;
    d_rect(L, X, Y, X + WW - 1, Y + H - 1, 6, WELL, LV_OPA_COVER);
    bool inf = V(GP_REPS) >= 33; int N = inf ? 16 : V(GP_REPS); float base = GRAIN_RATE_BEATS[V(GP_RATE)] * 60.f / V(GP_BPM), tot = 0, iv[33];
    for (int n = 0; n < N; n++) { float pr = N < 2 ? 0 : (float)n / (N - 1); iv[n] = base * exp2f(-V(GP_RAMP) / 100.f * 2 * pr); tot += iv[n]; }
    float sc = (WW - (inf ? 22 : 10)) / tot, x = 5; uint32_t now = lv_tick_get(); int cur = -1;
    for (int i = 0; i < NREP; i++) { const rvis_t *r = &S.rv[i]; if (r->t && now - r->t < r->dur && !r->skip) cur = inf ? r->n % 16 : r->n; }
    for (int n = 0; n < N; n++) {
        float p = shape(N < 2 ? 0 : (float)n / (N - 1));
#define CV(k) (V(k) + (V(k + 1) - V(k)) * p)
        int w = (int)fmaxf(2, iv[n] * V(GP_GATE) / 100 * sc - 1), hh = 4 + (int)(CV(GP_C_SIZE0) / 500 * 16), cy = Y + H / 2 - (int)(CV(GP_C_PITCH0) / 24 * (H / 2 - 10));
        d_rect(L, X + (int)x, cy - hh / 2, X + (int)x + w, cy + hh / 2, 2, lerpc(LIME, PUR, CV(GP_C_FX0) / 100), (lv_opa_t)(77 + 178 * CV(GP_C_VOL0) / 100));
        if (n == cur) d_border(L, X + (int)x - 2, cy - hh / 2 - 2, X + (int)x + w + 2, cy + hh / 2 + 2, 3, 0xFFFFFF, 1);
#undef CV
        x += iv[n] * sc;
    }
    if (inf) d_text(L, X + WW - 20, Y + H / 2 - 6, X + WW - 2, "inf", MUT, LV_TEXT_ALIGN_CENTER);
}

/* ---------- events */
static void tab_ev(lv_event_t *e) { cp_grain_set_tab((grain_tab_t)(intptr_t)lv_event_get_user_data(e)); }
static void sk_ev(lv_event_t *e) {
    int k = (int)(intptr_t)lv_event_get_user_data(e); S.selk[S.tab] = k;
    if (k >= 0) pop_param(k);
    else if (k != SK_SLICE) { uint16_t t = k == SK_TS ? S.p->trim_s : S.p->trim_e; char b[16]; snprintf(b, sizeof b, "%u.%02u s", t / 1000, t % 1000 / 10); pop(k == SK_TS ? "SAMPLE START" : "SAMPLE END", b, S.dur ? t * 100 / S.dur : 0); }
    refresh();
}
static void set_trim(int which, int ms) {
    grain_patch_t *p = S.p; if (!S.dur) return;
    if (which == SK_TS) p->trim_s = clampi(ms, 0, p->trim_e - 200); else p->trim_e = clampi(ms, p->trim_s + 200, S.dur);
    reslice(); uint16_t t = which == SK_TS ? p->trim_s : p->trim_e; char b[16]; snprintf(b, sizeof b, "%u.%02u s", t / 1000, t % 1000 / 10);
    pop(which == SK_TS ? "SAMPLE START" : "SAMPLE END", b, t * 100 / S.dur);
}
static int drag_trim;
static void wave_ev(lv_event_t *e) {
    if (!S.dur) return;
    lv_point_t pt; local_pt(e, &pt); int x = clampi(pt.x, 0, WW - 1); uint32_t t = (uint32_t)x * S.dur / WW; grain_patch_t *p = S.p;
    if (lv_event_get_code(e) == LV_EVENT_PRESSED) {
        int hs = p->trim_s * WW / S.dur, he = p->trim_e * WW / S.dur;
        drag_trim = 0;
        if (abs(x - hs) < 8 || abs(x - he) < 8 || t < p->trim_s || t > p->trim_e) drag_trim = abs(x - hs) <= abs(x - he) ? SK_TS : SK_TE;
        if (!drag_trim) { int i = 0, ns = nslices(); while (i < ns - 1 && t >= p->bounds[i + 1]) i++; S.sel = p->mode == GS_EQ8 ? i * 2 : i; S.selk[GT_SAMPLE] = SK_SLICE; S.dirty = true; lv_obj_invalidate(U.cv); return; }
        S.selk[GT_SAMPLE] = drag_trim;
    }
    if (drag_trim) { set_trim(drag_trim, (int)t); S.dirty = true; lv_obj_invalidate(U.cv); }
}
static void frag_ev(lv_event_t *e) { lv_point_t pt; local_pt(e, &pt); V(GP_POS) = clampi(pt.x * 100 / WW, 0, 100); S.selk[GT_GRAIN] = GP_POS; send(); pop_param(GP_POS); S.dirty = true; lv_obj_invalidate(U.cv); }
/* The finger is off the view: the rest of the screen catches up with the drag. */
static void drag_end(lv_event_t *e) { (void)e; if (S.dirty) { S.dirty = false; refresh(); } }
static void win_ev(lv_event_t *e) { V(GP_WIN) = (int)(intptr_t)lv_event_get_user_data(e); send(); refresh(); }
static void blk_ev(lv_event_t *e) { static const int8_t K[4] = {GP_CUT, GP_BITS, GP_DSEND, GP_RSEND}; S.fxsel = (int)(intptr_t)lv_event_get_user_data(e); S.selk[GT_FX] = K[S.fxsel]; refresh(); }
static void tg_ev(lv_event_t *e) { V(GP_TG) ^= 1 << (int)(intptr_t)lv_event_get_user_data(e); send(); refresh(); }
static void cyc(int k) { V(k) = V(k) >= PD[k].mx ? PD[k].mn : V(k) + 1; send(); }
static void cycle_latch(void);
static void set_freeze(bool on);
static void all_release(void) { for (int i = 0; i < S.nheld; i++) E(note_off, S.held[i].key); S.nheld = 0; }
enum { A_LOAD, A_RECIN, A_MODE, A_KEYS, A_GPAGE, A_WIN, A_FREEZE, A_RON, A_RPAGE, A_PRESET, A_LATCH, A_SHAPE, A_SCALE, A_FTYPE, A_DTIME, A_PING, A_KILL };
static void act_ev(lv_event_t *e) {
    int a = (int)(intptr_t)lv_event_get_user_data(e); char b[16];
    switch (a) {
    case A_LOAD: E0(load); break;
    case A_RECIN: E(rec_in, 4000); pop("REC IN", "4.0 s", 100); break;
    case A_MODE: S.p->mode = (S.p->mode + 1) % 3; reslice(); pop("SLICE MODE", E_MODE[S.p->mode], (S.p->mode + 1) * 33); break;
    case A_KEYS: S.keys = !S.keys; all_release(); break;
    case A_GPAGE: S.gpage = !S.gpage; S.selk[GT_GRAIN] = S.gpage ? GP_FINE : GP_SIZE; break;
    case A_WIN: cyc(GP_WIN); break;
    case A_FREEZE: set_freeze(!S.freeze); break;
    case A_RON: V(GP_RON) ^= 1; send(); break;
    case A_RPAGE: S.curves = !S.curves; S.selk[GT_REPEAT] = S.curves ? GP_C_SIZE1 : GP_RATE; break;
    case A_PRESET: S.preset = (S.preset + 1) % 8; grain_apply_preset(S.p, S.preset); send(); pop("REPEATER PRESET", GRAIN_PRESET_NAMES[S.preset], (S.preset + 1) * 100 / 8); break;
    case A_LATCH: cycle_latch(); break;
    case A_SHAPE: cyc(GP_SHAPE); S.preset = -1; break;
    case A_SCALE: cyc(GP_SCALE); S.preset = -1; break;
    case A_FTYPE: cyc(GP_FTYPE); S.fxsel = 0; break;
    case A_DTIME: cyc(GP_DTIME); S.fxsel = 2; break;
    case A_PING: V(GP_PING) ^= 1; send(); break;
    case A_KILL: E0(kill_tails); pop("KILL TAILS", "delay + reverb", 0); break;
    }
    (void)b; refresh();
}
static void latch_ev(lv_event_t *e) { (void)e; cycle_latch(); refresh(); }
static void rec_ev(lv_event_t *e) { (void)e; S.rec = !S.rec; if (S.rec) S.rec_t0 = lv_tick_get(); else pop("SAVED", "REC/GRAIN_001.wav", 100); E(rec, S.rec); refresh(); }

/* ---------- builders */
static lv_obj_t *tile(int k, int x, int y, int w, int h, bool big) {
    lv_obj_t *t = btn(U.body, x, y - 58, w, h, PANEL, sk_ev, k); lv_obj_set_style_radius(t, 6, 0); selb(t, S.selk[S.tab] == k);
    lv_obj_t *l = lbl(t, &lv_font_montserrat_10, MUT, PD[k].lab); lv_obj_set_pos(l, 7, 3);
    char v[16]; fmt(k, v, sizeof v); lv_obj_t *vl = lbl(t, big ? &lv_font_montserrat_18 : &lv_font_montserrat_14, TXT, v); lv_obj_set_pos(vl, 7, big ? 17 : 13);
    return t;
}
static lv_obj_t *drawobj(int x, int y, int w, int h, lv_event_cb_t draw, lv_event_cb_t press, bool drag) {
    lv_obj_t *o = lv_obj_create(U.body); lv_obj_remove_style_all(o); lv_obj_set_pos(o, x, y - 58); lv_obj_set_size(o, w, h); lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(o, draw, LV_EVENT_DRAW_MAIN, NULL);
    if (press) { lv_obj_add_flag(o, LV_OBJ_FLAG_CLICKABLE); lv_obj_add_event_cb(o, press, LV_EVENT_PRESSED, NULL); if (drag) lv_obj_add_event_cb(o, press, LV_EVENT_PRESSING, NULL);
        lv_obj_add_event_cb(o, drag_end, LV_EVENT_RELEASED, NULL); lv_obj_add_event_cb(o, drag_end, LV_EVENT_PRESS_LOST, NULL); }
    U.cv = o; return o;
}
static void info_cell(int i, int key, const char *lab, const char *val) {
    lv_obj_t *c = btn(U.body, 4 + i * 79, 144 - 58, 76, 24, PANEL, key ? sk_ev : nullptr, key); if (!key) lv_obj_remove_flag(c, LV_OBJ_FLAG_CLICKABLE);
    selb(c, key && S.selk[GT_SAMPLE] == key);
    lv_obj_set_flex_flow(c, LV_FLEX_FLOW_ROW); lv_obj_set_flex_align(c, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER); lv_obj_set_style_pad_column(c, 4, 0);
    lbl(c, &lv_font_montserrat_10, MUT, lab); lbl(c, &lv_font_montserrat_10, TXT, val);
}
static void build_body(void) {
    lv_obj_clean(U.body); U.cv = NULL; char b[24];
    switch (S.tab) {
    case GT_SAMPLE: {
        drawobj(4, 58, WW, 82, wave_draw, wave_ev, true); uint16_t ra = 0, rb = 0; if (S.dur) region(S.sel, &ra, &rb);
        snprintf(b, sizeof b, "%02d/%d", S.sel + 1, nslices()); info_cell(0, SK_SLICE, "SLICE", b);
        snprintf(b, sizeof b, "%u.%02u s", S.p->trim_s / 1000, S.p->trim_s % 1000 / 10); info_cell(1, SK_TS, "START", b);
        snprintf(b, sizeof b, "%u.%02u s", S.p->trim_e / 1000, S.p->trim_e % 1000 / 10); info_cell(2, SK_TE, "END", b);
        snprintf(b, sizeof b, "%u ms", rb - ra); info_cell(3, 0, "LEN", b);
    } break;
    case GT_GRAIN:
        drawobj(4, 58, WW, 42, frag_draw, frag_ev, true);
        if (!S.gpage) { static const int8_t K[8] = {GP_POS, GP_SIZE, GP_DENS, GP_SPRAY, GP_SCAN, GP_PITCH, GP_REV, GP_SPREAD}; for (int i = 0; i < 8; i++) tile(K[i], 4 + (i % 4) * 79, 104 + (i / 4) * 34, 76, 30, false); }
        else {
            static const int8_t K[4] = {GP_FINE, GP_PRND, GP_ATT, GP_REL}; for (int i = 0; i < 4; i++) tile(K[i], 4 + i * 79, 104, 76, 30, false);
            for (int w = 0; w < 4; w++) {
                lv_obj_t *t = btn(U.body, 4 + w * 79, 138 - 58, 76, 30, PANEL, win_ev, w); lv_obj_set_style_radius(t, 6, 0); bool on = V(GP_WIN) == w; selb(t, on);
                lv_obj_t *l = lbl(t, &lv_font_montserrat_10, MUT, E_WIN[w]); lv_obj_set_pos(l, 7, 2);
                for (int i = 0; i < 22; i++) { float x = i / 21.f, y;
                    y = w == 0 ? .5f - .5f * cosf(6.2832f * x) : w == 1 ? 1 - fabsf(2 * x - 1) : w == 2 ? (x < .2f ? .5f - .5f * cosf(3.14159f * x / .2f) : x > .8f ? .5f - .5f * cosf(3.14159f * (1 - x) / .2f) : 1) : (x < .04f ? x / .04f : expf(-(x - .04f) * 5) * (1 - x) / .96f);
                    U.winp[w][i].x = 7 + x * 56; U.winp[w][i].y = 27 - y * 12; }
                lv_obj_t *ln = lv_line_create(t); lv_line_set_points(ln, U.winp[w], 22); lv_obj_set_style_line_width(ln, 2, 0); lv_obj_set_style_line_color(ln, C(on ? LIME : DIMT), 0); lv_obj_set_style_line_rounded(ln, true, 0);
            }
        }
        break;
    case GT_REPEAT:
        drawobj(4, 58, WW, 42, rep_draw, NULL, false);
        if (!V(GP_RON)) { lv_obj_t *o = box(U.body, 4, 0, WW, 42, 6, BG); lv_obj_set_style_bg_opa(o, 210, 0); lv_obj_t *l = lbl(o, &lv_font_montserrat_10, MUT, "REPEATER OFF · PADS PLAY GRAIN STREAMS"); lv_obj_center(l); }
        if (!S.curves) { static const int8_t K[8] = {GP_RATE, GP_RAMP, GP_REPS, GP_ORDER, GP_STEP, GP_GATE, GP_PROB, GP_SCANREP}; for (int i = 0; i < 8; i++) tile(K[i], 4 + (i % 4) * 79, 104 + (i / 4) * 34, 76, 30, false); }
        else for (int c = 0; c < 4; c++) {
            int k0 = GP_C_SIZE0 + c * 2; lv_obj_t *t = box(U.body, 4 + c * 79, 104 - 58, 76, 64, 6, PANEL);
            lv_obj_t *l = lbl(t, &lv_font_montserrat_10, MUT, PD[k0].lab); lv_obj_set_pos(l, 7, 3);
            float mn = PD[k0].mn, rg = PD[k0].mx - PD[k0].mn;
            for (int i = 0; i <= 20; i++) { float p = shape(i / 20.f), v = (V(k0) + (V(k0 + 1) - V(k0)) * p - mn) / rg; U.curp[c][i].x = 7 + i * 62 / 20.f; U.curp[c][i].y = 38 - v * 19; }
            lv_obj_t *ln = lv_line_create(t); lv_line_set_points(ln, U.curp[c], 21); lv_obj_set_style_line_width(ln, 2, 0); lv_obj_set_style_line_color(ln, C(PUR), 0); lv_obj_set_style_line_rounded(ln, true, 0);
            for (int h = 0; h < 2; h++) {
                int k = k0 + h; bool on = S.selk[GT_REPEAT] == k; lv_obj_t *hb = btn(t, h ? 39 : 3, 41, 34, 20, on ? LIME : BG, sk_ev, k); lv_obj_set_style_radius(hb, 4, 0);
                if (c == 0) snprintf(b, sizeof b, "%d", V(k)); else if (c == 1) snprintf(b, sizeof b, "%+d", V(k)); else snprintf(b, sizeof b, "%d%%", V(k));
                lv_obj_t *hl = lbl(hb, &lv_font_montserrat_10, on ? INK : TXT, b); lv_obj_center(hl);
            }
        }
        break;
    case GT_FX: {
        static const char *BN[4] = {"FILTER", "CRUSH", "DELAY", "REVERB"};
        for (int i = 0; i < 4; i++) {
            lv_obj_t *t = btn(U.body, 4 + i * 79, 0, 76, 34, PANEL, blk_ev, i); lv_obj_set_style_radius(t, 6, 0); selb(t, S.fxsel == i);
            lv_obj_t *l = lbl(t, &lv_font_montserrat_10, MUT, BN[i]); lv_obj_set_pos(l, 7, 2);
            if (i == 0) snprintf(b, sizeof b, "%s %d", E_FT[V(GP_FTYPE)], V(GP_CUT)); else if (i == 1) snprintf(b, sizeof b, "%d bit", V(GP_BITS));
            else if (i == 2) snprintf(b, sizeof b, "%s", E_DT[V(GP_DTIME)]); else snprintf(b, sizeof b, "SIZE %d", V(GP_RSIZE));
            lv_obj_t *v = lbl(t, &lv_font_montserrat_14, TXT, b); lv_obj_set_pos(v, 7, 13);
            int s = i == 0 ? (V(GP_TG) & 1 ? 100 : 0) : i == 1 ? V(GP_CMIX) : i == 2 ? V(GP_DSEND) : V(GP_RSEND);
            lv_obj_t *bar = box(t, 7, 30, 62, 2, 1, BG); if (s) box(bar, 0, 0, 62 * s / 100, 2, 1, PUR);
        }
        static const int8_t TL[4][4] = {{GP_FTYPE, GP_CUT, GP_RES, -1}, {GP_BITS, GP_CRATE, GP_CMIX, -1}, {GP_DTIME, GP_DFB, GP_PING, GP_DSEND}, {GP_RSIZE, GP_RDAMP, GP_RSEND, -1}};
        for (int i = 0; i < 4; i++) if (TL[S.fxsel][i] >= 0) tile(TL[S.fxsel][i], 4 + i * 79, 96, 76, 44, true);
        lv_obj_t *l = lbl(U.body, &lv_font_montserrat_10, MUT, "FX CURVE >"); lv_obj_set_pos(l, 8, 144 - 58 + 6);
        static const char *TG[4] = {"CUTOFF", "CRUSH", "DELAY", "REVERB"};
        for (int i = 0; i < 4; i++) { bool on = V(GP_TG) >> i & 1; lv_obj_t *t = btn(U.body, 72 + i * 61, 144 - 58, 58, 24, on ? PUR : PANEL, tg_ev, i); lv_obj_t *tl = lbl(t, &lv_font_montserrat_10, on ? INK : TXT, TG[i]); lv_obj_center(tl); }
    } break;
    }
}
static void act(int i, int id, const char *t, const char *sub, uint32_t bg) {
    lv_obj_t *b = btn(U.act, i * 79, 0, 76, 30, bg, act_ev, id); bool dark = bg != PANEL;
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_ROW); lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER); lv_obj_set_style_pad_column(b, 4, 0);
    lbl(b, &lv_font_montserrat_10, dark ? INK : TXT, t); if (sub) lbl(b, &lv_font_montserrat_10, dark ? 0x2E4A14 : MUT, sub);
}
static void build_act(void) {
    lv_obj_clean(U.act); char b[12];
    switch (S.tab) {
    case GT_SAMPLE: act(0, A_LOAD, "LOAD", 0, PANEL); act(1, A_RECIN, "REC IN", 0, PANEL); act(2, A_MODE, "SLICE", E_MODE[S.p->mode], PANEL); act(3, A_KEYS, "KEYS", 0, S.keys ? LIME : PANEL); break;
    case GT_GRAIN: snprintf(b, sizeof b, "%d/2", S.gpage + 1); act(0, A_GPAGE, "PAGE", b, PANEL); act(1, A_WIN, "WINDOW", E_WIN[V(GP_WIN)], PANEL); act(2, A_FREEZE, "FREEZE", 0, S.freeze ? BLU : PANEL); act(3, A_KEYS, "KEYS", 0, S.keys ? LIME : PANEL); break;
    case GT_REPEAT:
        act(0, A_RON, V(GP_RON) ? "REPEAT ON" : "REPEAT OFF", 0, V(GP_RON) ? LIME : PANEL);
        if (!S.curves) { act(1, A_RPAGE, "RHYTHM", "/ CURVES", PANEL); act(2, A_PRESET, "PRESET", S.preset >= 0 ? GRAIN_PRESET_NAMES[S.preset] : "USER", PANEL); act(3, A_LATCH, S.latch ? E_LATCH[S.lmode] : "LATCH", 0, S.latch ? LIME : PANEL); }
        else { act(1, A_RPAGE, "CURVES", "/ RHYTHM", PANEL); act(2, A_SHAPE, "SHAPE", E_SHP[V(GP_SHAPE)], PANEL); act(3, A_SCALE, "SCALE", E_SCL[V(GP_SCALE)], PANEL); }
        break;
    case GT_FX: act(0, A_FTYPE, "FILTER", E_FT[V(GP_FTYPE)], PANEL); act(1, A_DTIME, "TIME", E_DT[V(GP_DTIME)], PANEL); act(2, A_PING, "PING-PONG", 0, V(GP_PING) ? LIME : PANEL); act(3, A_KILL, "KILL TAILS", 0, PANEL); break;
    }
}
static void chip(const char *t, uint32_t bg, uint32_t fg, uint32_t dot, bool grow) {
    lv_obj_t *c = lv_obj_create(U.src); lv_obj_remove_style_all(c); lv_obj_set_height(c, 22); lv_obj_set_width(c, LV_SIZE_CONTENT);
    lv_obj_set_style_radius(c, 5, 0); lv_obj_set_style_bg_color(c, C(bg), 0); lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0); lv_obj_set_style_pad_hor(c, 8, 0);
    lv_obj_set_flex_flow(c, LV_FLEX_FLOW_ROW); lv_obj_set_flex_align(c, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER); lv_obj_set_style_pad_column(c, 5, 0);
    lv_obj_remove_flag(c, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
    if (dot) box(c, 0, 0, 7, 7, 2, dot);
    lv_obj_t *l = lbl(c, &lv_font_montserrat_10, fg, t);
    if (grow) { lv_obj_set_style_min_width(c, 0, 0); lv_obj_set_flex_grow(l, 1); lv_label_set_long_mode(l, LV_LABEL_LONG_DOT); lv_obj_set_width(l, LV_PCT(100)); lv_obj_set_width(c, 150); }
}
static void build_src(void) {
    static const char *NN[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
    lv_obj_clean(U.src); char b[40];
    snprintf(b, sizeof b, "%s · %u.%u s", S.name[0] ? S.name : "NO SAMPLE", S.dur / 1000, S.dur % 1000 / 100); chip(b, PANEL, TXT, scol(S.sel), true);
    chip(E_MODE[S.p->mode], PANEL, TXT, 0, false);
    if (S.freeze) chip("FREEZE", BLU, INK, 0, false);
    lv_obj_t *sp = lv_obj_create(U.src); lv_obj_remove_style_all(sp); lv_obj_set_height(sp, 22); lv_obj_set_flex_grow(sp, 1);
    if (S.keys) snprintf(b, sizeof b, "KEYS %s · %02d", NN[S.root], S.sel + 1); else snprintf(b, sizeof b, "SLICE %02d", S.sel + 1);
    chip(b, S.keys ? LIME : PANEL, S.keys ? INK : TXT, 0, false);
}
static void refresh(void) {
    lv_label_set_text_fmt(U.bpm, "%d", V(GP_BPM));
    lv_obj_set_style_bg_opa(U.latch, S.latch ? LV_OPA_COVER : 0, 0); lv_obj_set_style_text_color(lv_obj_get_child(U.latch, 0), C(S.latch ? MINT : 0x2A7A50), 0);
    lv_label_set_text(lv_obj_get_child(U.latch, 0), S.latch ? E_LATCH[S.lmode] : "LATCH");
    lv_obj_set_style_bg_color(U.rec, C(S.rec ? RED : INK), 0); if (!S.rec) lv_label_set_text(U.rec_l, "");
    for (int t = 0; t < 4; t++) { bool on = t == (int)S.tab; lv_obj_set_style_bg_color(U.tabs[t], C(on ? LIME : PANEL), 0); lv_obj_set_style_text_color(lv_obj_get_child(U.tabs[t], 0), C(on ? INK : 0xC3C8CE), 0); }
    build_src(); build_body(); build_act();
}
static void anim(lv_timer_t *t) {
    (void)t; static int lastc = -1; int c = S.count;
    if (c != lastc) { lastc = c; lv_label_set_text_fmt(U.gcn, "%d/32", c); lv_obj_set_width(U.gcb, 56 * c / 32); }
    if (S.rec) { uint32_t s = lv_tick_elaps(S.rec_t0) / 1000; lv_label_set_text_fmt(U.rec_l, "%lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60)); }
    if (U.cv && (int32_t)(S.vis_until + 40 - lv_tick_get()) > 0) lv_obj_invalidate(U.cv);
}

/* ---------- build */
lv_obj_t *cp_grain_create(lv_obj_t *parent, grain_patch_t *patch) {
    memset(&U, 0, sizeof U); S.p = patch; S.tab = GT_REPEAT; S.sel = 4; S.preset = 1; S.fxsel = 2;
    S.selk[GT_SAMPLE] = SK_SLICE; S.selk[GT_GRAIN] = GP_SIZE; S.selk[GT_REPEAT] = GP_RATE; S.selk[GT_FX] = GP_DSEND;
    U.root = lv_obj_create(parent); lv_obj_remove_style_all(U.root); lv_obj_set_size(U.root, 320, 240);
    lv_obj_set_style_bg_color(U.root, C(BG), 0); lv_obj_set_style_bg_opa(U.root, LV_OPA_COVER, 0); lv_obj_remove_flag(U.root, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *tb = box(U.root, 0, 0, 320, 30, 0, MINT);
    U.bpm = lbl(tb, &lv_font_montserrat_18, INK, ""); lv_obj_set_pos(U.bpm, 7, 5);
    lv_obj_t *bl = lbl(tb, &lv_font_montserrat_10, INK, "BPM"); lv_obj_set_pos(bl, 44, 11);
    U.latch = btn(tb, 72, 5, 52, 20, INK, latch_ev, 0); lv_obj_set_style_radius(U.latch, 4, 0); lv_obj_set_style_border_width(U.latch, 1, 0); lv_obj_set_style_border_color(U.latch, C(0x2A7A50), 0);
    lv_obj_t *ll = lbl(U.latch, &lv_font_montserrat_10, INK, "LATCH"); lv_obj_center(ll);
    lv_obj_t *gl = lbl(tb, &lv_font_montserrat_10, INK, "GRAINS"); lv_obj_set_pos(gl, 136, 11);
    U.gcn = lbl(tb, &lv_font_montserrat_14, INK, "0/32"); lv_obj_set_pos(U.gcn, 180, 7);
    lv_obj_t *gbg = box(tb, 224, 12, 56, 6, 3, 0x14C46A); U.gcb = box(gbg, 0, 0, 0, 6, 3, INK);
    U.rec = btn(tb, 289, 3, 28, 24, INK, rec_ev, 0); lv_obj_set_style_radius(U.rec, 4, 0);
    box(U.rec, 4, 7, 10, 10, 5, RED); U.rec_l = lbl(U.rec, &lv_font_montserrat_10, INK, ""); lv_obj_set_pos(U.rec_l, 15, 6);
    U.src = lv_obj_create(U.root); lv_obj_remove_style_all(U.src); lv_obj_set_pos(U.src, 4, 34); lv_obj_set_size(U.src, 312, 22);
    lv_obj_set_flex_flow(U.src, LV_FLEX_FLOW_ROW); lv_obj_set_style_pad_column(U.src, 4, 0); lv_obj_remove_flag(U.src, LV_OBJ_FLAG_SCROLLABLE);
    U.body = lv_obj_create(U.root); lv_obj_remove_style_all(U.body); lv_obj_set_pos(U.body, 0, 58); lv_obj_set_size(U.body, 320, 112); lv_obj_remove_flag(U.body, LV_OBJ_FLAG_SCROLLABLE);
    U.act = lv_obj_create(U.root); lv_obj_remove_style_all(U.act); lv_obj_set_pos(U.act, 4, 172); lv_obj_set_size(U.act, 312, 30); lv_obj_remove_flag(U.act, LV_OBJ_FLAG_SCROLLABLE);
    static const char *TN[4] = {"SAMPLE", "GRAIN", "REPEAT", "FX"};
    for (int t = 0; t < 4; t++) { U.tabs[t] = btn(U.root, 4 + t * 79, 206, 75, 30, PANEL, tab_ev, t); lv_obj_t *l = lbl(U.tabs[t], &lv_font_montserrat_14, TXT, TN[t]); lv_obj_center(l); }
    U.pop = box(U.root, 70, 94, 180, 52, 8, 0x0E0F11); lv_obj_set_style_border_width(U.pop, 1, 0); lv_obj_set_style_border_color(U.pop, C(0x3A3F46), 0);
    U.pop_l = lbl(U.pop, &lv_font_montserrat_10, MUT, ""); lv_obj_set_pos(U.pop_l, 12, 6);
    U.pop_v = lbl(U.pop, &lv_font_montserrat_18, TXT, ""); lv_obj_set_pos(U.pop_v, 12, 19);
    U.pop_bar = lv_bar_create(U.pop); lv_obj_set_size(U.pop_bar, 156, 3); lv_obj_set_pos(U.pop_bar, 12, 42);
    lv_obj_set_style_bg_color(U.pop_bar, C(0x2F343B), 0); lv_obj_set_style_bg_color(U.pop_bar, C(LIME), LV_PART_INDICATOR);
    lv_obj_add_flag(U.pop, LV_OBJ_FLAG_HIDDEN);
    U.anim_t = lv_timer_create(anim, 33, NULL);
    refresh(); return U.root;
}

/* ---------- API */
void cp_grain_set_engine(const cp_grain_engine_t *e) { if (e) { S.e = *e; S.has_e = true; send(); } else S.has_e = false; }
void cp_grain_set_tab(grain_tab_t t) { S.tab = t; refresh(); }
void cp_grain_forget(void) {
    if (U.anim_t) lv_timer_delete(U.anim_t);
    if (U.pop_t) lv_timer_delete(U.pop_t);
    memset(&U, 0, sizeof U);
}
void cp_grain_popup(const char *label, const char *value) { if (U.pop) pop(label, value, 100); }
void cp_grain_set_rec(bool on) { if (S.rec == on) return; S.rec = on; if (on) S.rec_t0 = lv_tick_get(); if (U.root) refresh(); }
void cp_grain_set_sample(const char *name, uint16_t dur, const int8_t *mm) {
    snprintf(S.name, sizeof S.name, "%s", name ? name : ""); S.dur = dur;
    if (mm) memcpy(S.ov, mm, sizeof S.ov); else memset(S.ov, 0, sizeof S.ov);
    S.p->trim_s = 0; S.p->trim_e = S.dur; reslice(); if (U.root) { if (!following()) pop("LOADED", S.name, 100); refresh(); }
}
static void add_grain(uint32_t now, uint16_t x, uint16_t w, uint16_t dur, int8_t pitch, uint8_t slice) {
    uint32_t i = S.gh % NGR; S.gv[i] = gvis_t{now, x, w, (uint16_t)(dur ? dur : 1), pitch, slice}; S.gh++;
    if ((int32_t)(now + dur - S.vis_until) > 0) S.vis_until = now + dur;
}
void cp_grain_on_grain(uint16_t x, uint16_t w, uint16_t dur, int8_t pitch, uint8_t slice) { add_grain(lv_tick_get(), x, w, dur, pitch, slice); }
static void add_repeat(uint32_t now, uint8_t n, uint8_t key, uint16_t dur, bool skip) {
    uint32_t i = S.rh % NREP; S.rv[i] = rvis_t{now, (uint16_t)(dur ? dur : 1), n, key, (uint8_t)skip}; S.rh++;
    if ((int32_t)(now + dur - S.vis_until) > 0) S.vis_until = now + dur;
}
void cp_grain_on_repeat(uint8_t n, uint8_t key, uint16_t dur, bool skip) { add_repeat(lv_tick_get(), n, key, dur, skip); }
void cp_grain_set_count(int n) { S.count = clampi(n, 0, 32); }

/* ---------- a computer that shows this CrossPad */
void cp_grain_param_range(int k, int &mn, int &mx) { mn = PD[k].mn; mx = PD[k].mx; }
void cp_grain_state(grain_feed::State &s) {
    s = grain_feed::State{};
    s.patch = *S.p; s.tab = (uint8_t)S.tab; s.sel = (uint8_t)S.sel; s.preset = (int8_t)S.preset; s.fxsel = (uint8_t)S.fxsel; s.lmode = (uint8_t)S.lmode;
    s.flags = (uint8_t)((S.freeze ? grain_feed::kFreeze : 0) | (S.keys ? grain_feed::kKeysOn : 0) | (S.rec ? grain_feed::kRec : 0) |
                        (S.gpage ? grain_feed::kGrainPage : 0) | (S.curves ? grain_feed::kCurves : 0));
    for (int i = 0; i < 4; i++) s.selk[i] = (int8_t)S.selk[i];
    s.phys = S.phys; s.recSec = S.rec ? (uint16_t)(lv_tick_elaps(S.rec_t0) / 1000) : 0; s.dur = S.dur;
    memcpy(s.name, S.name, sizeof s.name);
    s.nheld = (uint8_t)clampi(S.nheld, 0, 16);
    for (int i = 0; i < s.nheld; i++) s.held[i] = {(uint8_t)S.held[i].key, (uint8_t)S.held[i].slice, (uint8_t)S.held[i].semis};
}
void cp_grain_show_state(const grain_feed::State &s, uint32_t tick) {
    if (!S.p) return;
    const bool rec = s.flags & grain_feed::kRec;
    if (rec) S.rec_t0 = tick - (uint32_t)s.recSec * 1000u;
    grain_feed::State mine; cp_grain_state(mine);
    uint8_t a[grain_feed::kMaxState], b[grain_feed::kMaxState];
    grain_feed::State there = s; there.flags &= (uint8_t)~(grain_feed::kConfirm | grain_feed::kBrowser);
    mine.recSec = there.recSec;
    const size_t na = grain_feed::encodeState(mine, cp_grain_param_range, a), nb = grain_feed::encodeState(there, cp_grain_param_range, b);
    if (na == nb && !memcmp(a, b, na)) return;          /* nothing to build again */
    *S.p = s.patch; S.tab = (grain_tab_t)s.tab; S.sel = s.sel; S.preset = s.preset; S.fxsel = s.fxsel; S.lmode = s.lmode; S.latch = s.lmode != LM_OFF;
    S.freeze = s.flags & grain_feed::kFreeze; S.keys = s.flags & grain_feed::kKeysOn; S.rec = rec;
    S.gpage = s.flags & grain_feed::kGrainPage; S.curves = s.flags & grain_feed::kCurves;
    for (int i = 0; i < 4; i++) S.selk[i] = s.selk[i];
    S.phys = s.phys; S.dur = s.dur; memcpy(S.name, s.name, sizeof S.name);
    S.nheld = s.nheld; for (int i = 0; i < s.nheld; i++) S.held[i] = {s.held[i].key, s.held[i].slice, s.held[i].semis};
    if (!U.root) return;
    if (S.dirty) { if (U.cv) lv_obj_invalidate(U.cv); }  /* a finger on a view: built again on release */
    else refresh();
}
const int8_t *cp_grain_wave(void) { return S.ov; }
void cp_grain_show_wave(const int8_t *mm) {
    if (!memcmp(S.ov, mm, sizeof S.ov)) return;
    memcpy(S.ov, mm, sizeof S.ov); if (U.cv) lv_obj_invalidate(U.cv);
}
const int8_t *cp_grain_frag(uint16_t &a, uint16_t &b) {
    if (S.tab != GT_GRAIN || S.fr_b <= S.fr_a) return nullptr;
    a = S.fr_a; b = S.fr_b; return S.fr;
}
void cp_grain_show_frag(uint16_t a, uint16_t b, const int8_t *mm) {
    if (a == S.fr_a && b == S.fr_b && !memcmp(S.fr, mm, sizeof S.fr)) return;
    S.fr_a = a; S.fr_b = b; memcpy(S.fr, mm, sizeof S.fr); if (U.cv) lv_obj_invalidate(U.cv);
}
void cp_grain_show_moving(const grain_feed::Moving &m, uint32_t tick) {
    for (int i = 0; i < m.ng; i++) { const grain_feed::Grain &g = m.grains[i]; add_grain(tick - g.age, g.x, g.w, g.dur, g.pitch, g.pad); }
    for (int i = 0; i < m.nr; i++) { const grain_feed::Repeat &r = m.repeats[i]; add_repeat(tick - r.age, r.n, r.key, r.dur, r.skip != 0); }
    cp_grain_set_count(m.count);
}

/* LATCH: OFF -> LATCH (pads toggle, held together) -> FOLLOW (one pad at a time: the next replaces it and the
 * Repeater goes on in its rhythm, the same pad again lets go) -> FREE (one pad at a time: each hit cuts the one
 * before and starts its own sequence; the last one keeps sounding) -> OFF. */
static void drop_held(int i) { E(note_off, S.held[i].key); memmove(&S.held[i], &S.held[i + 1], (S.nheld - i - 1) * sizeof(held_t)); S.nheld--; }
static void cycle_latch(void) {
    S.lmode = (S.lmode + 1) % 4; S.latch = S.lmode != LM_OFF;
    if (!S.latch) { int j = 0; for (int i = 0; i < S.nheld; i++) { if (S.phys >> S.held[i].key & 1) S.held[j++] = S.held[i]; else E(note_off, S.held[i].key); } S.nheld = j; }
    else if (S.lmode != LM_LATCH) while (S.nheld > 1) drop_held(0);   /* one pad at a time: the last one stays */
    pop("LATCH", S.latch ? E_LATCH[S.lmode] : "OFF", S.lmode * 33);
}
static void set_freeze(bool on) { S.freeze = on; E(freeze, on); pop("FREEZE", on ? "ON" : "OFF", on ? 100 : 0); }
void cp_grain_encoder_click(void) { cycle_latch(); refresh(); }
void cp_grain_encoder_double(void) { set_freeze(!S.freeze); refresh(); }

void cp_grain_pad(int k, bool down, float vel) {
    if (k < 0 || k > 15 || !S.dur) return;
    int at = -1; for (int i = 0; i < S.nheld; i++) if (S.held[i].key == k) at = i;
    if (down) {
        S.phys |= 1u << k;
        if (S.lmode == LM_FREE) {   /* cuts whatever sounds, the same pad included, and starts over */
            if (!S.keys) S.sel = k;
            held_t h = {k, region_of(S.keys ? S.sel : k), S.keys ? k : 0}; S.held[0] = h; S.nheld = 1;
            E(note_cut, h.key, h.slice, h.semis, vel); refresh(); return;
        }
        if (at >= 0 && S.latch) { drop_held(at); refresh(); return; }
        if (at >= 0) return;
        if (!S.keys) S.sel = k;
        if (S.lmode == LM_FOLLOW) {   /* the new pad first, then the old one goes: the Repeater never sees none */
            held_t h = {k, region_of(S.keys ? S.sel : k), S.keys ? k : 0};
            E(note_on, h.key, h.slice, h.semis, vel);
            while (S.nheld) drop_held(0);
            grain_feed::append(S.held, S.nheld, h); refresh(); return;
        }
        if (S.keys && S.nheld >= 4) { E(note_off, S.held[0].key); memmove(&S.held[0], &S.held[1], (S.nheld - 1) * sizeof(held_t)); S.nheld--; }
        held_t h = {k, region_of(S.keys ? S.sel : k), S.keys ? k : 0};
        if (!grain_feed::append(S.held, S.nheld, h)) return;
        E(note_on, h.key, h.slice, h.semis, vel);
    } else {
        S.phys &= ~(1u << k); if (S.latch || at < 0) return;
        E(note_off, k); memmove(&S.held[at], &S.held[at + 1], (S.nheld - at - 1) * sizeof(held_t)); S.nheld--;
    }
    refresh();
}
uint32_t cp_grain_pad_color(int k) {
    if (k < 0 || k > 15) return 0;
    uint32_t now = lv_tick_get(), c = S.keys ? scol(S.sel) : scol(k);
    for (int i = 0; i < S.nheld; i++) if (S.held[i].key == k) return c;
    for (int i = 0; i < NREP; i++) { const rvis_t *r = &S.rv[i]; if (r->t && r->key == k && !r->skip && now - r->t < r->dur / 2u) return 0xFFFFFF; }
    if (S.keys) { int n = k % 12; bool black = n == 1 || n == 3 || n == 6 || n == 8 || n == 10; return dimc(c, black ? 14 : 6); }
    int act = 0; for (int g = 0; g < NGR; g++) if (grain_live(&S.gv[g], now) && S.gv[g].pad == k) act++;
    if (act) return dimc(c, act > 2 ? 2 : 3);
    return dimc(c, k == S.sel ? 3 : 7);
}
void cp_grain_encoder(int d, bool held) {
    if (!d) return;
    grain_patch_t *p = S.p; char b[20];
    if (held && S.tab == GT_SAMPLE) {
        if (!S.dur) return;
        int ns = nslices(), r = region_of(S.sel), i = r < ns - 1 ? r + 1 : r;
        if (i <= 0 || i >= ns) i = r;
        p->bounds[i] = clampi(p->bounds[i] + d * 10, p->bounds[i - 1] + 20, p->bounds[i + 1] - 20);
        S.fr_a = S.fr_b = 0; send(); snprintf(b, sizeof b, "%u.%02u s", p->bounds[i] / 1000, p->bounds[i] % 1000 / 10);
        char l[24]; snprintf(l, sizeof l, "SLICE %02d %s", r + 1, r < ns - 1 ? "END" : "START"); pop(l, b, p->bounds[i] * 100 / S.dur);
    } else if (held) { V(GP_BPM) = clampi(V(GP_BPM) + d, 60, 200); send(); pop_param(GP_BPM); }
    else if (S.tab == GT_SAMPLE) {
        int sk = S.selk[GT_SAMPLE];
        if (sk == SK_SLICE) { S.sel = clampi(S.sel + d, 0, 15); snprintf(b, sizeof b, "%02d", S.sel + 1); pop("SLICE", b, S.sel * 100 / 15); }
        else set_trim(sk, (sk == SK_TS ? p->trim_s : p->trim_e) + d * 10);
    } else {
        int k = S.selk[S.tab]; const pdef_t *pd = &PD[k]; V(k) = clampi(V(k) + d * pd->st, pd->mn, pd->mx);
        if (k >= GP_RATE && k <= GP_C_VOL1) S.preset = -1;
        send(); pop_param(k);
    }
    (void)clampf; refresh();
}
