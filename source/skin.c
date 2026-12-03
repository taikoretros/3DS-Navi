/*
 * The app's look for the bottom screen: see include/skin.h.
 *
 * Everything is drawn in code. The background-picture hooks stay so a picture can
 * be added later: raw RGB565, tiled into a 512x256 texture in Morton (8x8) order
 * as it is loaded. No pictures are built in.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "skin.h"

#define TEX_W 512
#define TEX_H 256
#define BOTTOM_W 320
#define BOTTOM_H 240

/* ---- The one resident picture -------------------------------------------- */

static C3D_Tex g_tex;
static bool g_tex_ok = false;
static SkinBg g_loaded = SKIN_BG_NONE;
static C2D_Image g_image;
static Tex3DS_SubTexture g_sub;

static void release_texture(void) {
    if (g_tex_ok) C3D_TexDelete(&g_tex);
    g_tex_ok = false;
    g_loaded = SKIN_BG_NONE;
}

/* Morton (Z-order) index of pixel (x, y) inside an 8x8 tile, as the GPU expects. */
static u32 morton8(u32 x, u32 y) {
    return (x & 1) | ((y & 1) << 1) | ((x & 2) << 1) | ((y & 2) << 2) | ((x & 4) << 2) | ((y & 4) << 3);
}

/* Tiles a w x h RGB565 picture into the top-left of a TEX_W x TEX_H texture.
 * The rest of the texture stays black and the sub-texture leaves it out. */
static bool load_picture(const u8* px, u32 size, int w, int h) {
    if (!px || size != (u32)(w * h * 2)) return false;
    release_texture();
    if (!C3D_TexInit(&g_tex, TEX_W, TEX_H, GPU_RGB565)) return false;
    g_tex_ok = true;
    C3D_TexSetFilter(&g_tex, GPU_LINEAR, GPU_NEAREST);
    C3D_TexSetWrap(&g_tex, GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE);

    u16* dst = (u16*)g_tex.data;
    u32 tile = 0;
    for (int by = 0; by < TEX_H; by += 8) {
        for (int bx = 0; bx < TEX_W; bx += 8, tile++) {
            for (int y = 0; y < 8; y++) {
                for (int x = 0; x < 8; x++) {
                    int sx = bx + x, sy = by + y;
                    u16 v = 0;
                    if (sx < w && sy < h) {
                        const u8* p = px + 2 * (sy * w + sx);
                        v = (u16)(p[0] | (p[1] << 8));
                    }
                    dst[tile * 64 + morton8((u32)x, (u32)y)] = v;
                }
            }
        }
    }
    C3D_TexFlush(&g_tex);

    g_image.tex = &g_tex;
    g_image.subtex = &g_sub;
    g_sub.width = (u16)w;
    g_sub.height = (u16)h;
    g_sub.left = 0.0f;
    g_sub.top = 1.0f;
    g_sub.right = (float)w / (float)TEX_W;
    g_sub.bottom = 1.0f - (float)h / (float)TEX_H;
    return true;
}

static bool bottom_picture(SkinBg bg, const u8** px, u32* size) {
    (void)bg; (void)px; (void)size;
    return false;
}

/* ---- Public: pictures ----------------------------------------------------- */

void skin_bg_select(SkinBg bg) {
    if (bg == g_loaded) return;
    release_texture();
    if (bg == SKIN_BG_NONE) return;

    const u8* px = NULL;
    u32 size = 0;
    if (!bottom_picture(bg, &px, &size)) return;
    if (load_picture(px, size, BOTTOM_W, BOTTOM_H)) g_loaded = bg;
}

bool skin_bg_draw_bottom(void) {
    if (!g_tex_ok || g_loaded == SKIN_BG_NONE) return false;
    C2D_DrawImageAt(g_image, 0.0f, 0.0f, 0.0f, NULL, 1.0f, 1.0f);
    /* Dim it: the text on top has to stay readable. */
    C2D_DrawRectSolid(0.0f, 0.0f, 0.05f, (float)BOTTOM_W, (float)BOTTOM_H,
                      C2D_Color32f(0.0f, 0.02f, 0.07f, 0.55f));
    return true;
}

/* ---- Public: drawn chrome ------------------------------------------------- */

static void vgradient(float x, float y, float z, float w, float h, u32 top, u32 bottom) {
    C2D_DrawRectangle(x, y, z, w, h, top, top, bottom, bottom);
}

void skin_draw_backdrop(float w, float h) {
    vgradient(0.0f, 0.0f, 0.0f, w, h,
              C2D_Color32f(0.03f, 0.07f, 0.18f, 1.0f),
              C2D_Color32f(0.01f, 0.02f, 0.07f, 1.0f));
}

void skin_draw_card(float x, float y, float w, float h, float z) {
    vgradient(x, y, z, w, h,
              C2D_Color32f(0.06f, 0.12f, 0.30f, 0.78f),
              C2D_Color32f(0.02f, 0.05f, 0.15f, 0.78f));
    C2D_DrawRectSolid(x, y, z + 0.01f, w, 1.0f, C2D_Color32f(0.25f, 0.45f, 0.75f, 0.80f));
}

void skin_draw_header(float w, float h, float z) {
    vgradient(0.0f, 0.0f, z, w, h,
              C2D_Color32f(0.07f, 0.16f, 0.40f, 0.92f),
              C2D_Color32f(0.02f, 0.05f, 0.16f, 0.92f));
    C2D_DrawRectSolid(0.0f, h - 2.0f, z + 0.01f, w, 2.0f, C2D_Color32f(0.30f, 0.85f, 1.0f, 1.0f));
}

void skin_draw_button(float x, float y, float w, float h, SkinButtonState state, float z) {
    u32 top, bottom, edge, shade;
    switch (state) {
        case SKIN_BTN_ACTIVE:
            top    = C2D_Color32f(0.20f, 0.62f, 0.80f, 1.0f);
            bottom = C2D_Color32f(0.04f, 0.24f, 0.42f, 1.0f);
            edge   = C2D_Color32f(0.72f, 0.95f, 1.0f, 1.0f);
            break;
        case SKIN_BTN_PRESSED:
            top    = C2D_Color32f(0.62f, 0.92f, 1.0f, 1.0f);
            bottom = C2D_Color32f(0.22f, 0.52f, 0.78f, 1.0f);
            edge   = C2D_Color32f(0.95f, 1.0f, 1.0f, 1.0f);
            break;
        default:
            top    = C2D_Color32f(0.22f, 0.33f, 0.62f, 1.0f);
            bottom = C2D_Color32f(0.03f, 0.07f, 0.24f, 1.0f);
            edge   = C2D_Color32f(0.60f, 0.74f, 0.96f, 1.0f);
            break;
    }
    shade = C2D_Color32f(0.01f, 0.02f, 0.08f, 1.0f);
    vgradient(x, y, z, w, h, top, bottom);
    C2D_DrawRectSolid(x, y, z + 0.01f, w, 1.0f, edge);
    C2D_DrawRectSolid(x, y + h - 1.0f, z + 0.01f, w, 1.0f, shade);
}

u32 skin_button_text(SkinButtonState state) {
    if (state == SKIN_BTN_PRESSED) return C2D_Color32f(0.02f, 0.05f, 0.12f, 1.0f);
    return C2D_Color32f(0.96f, 0.98f, 1.0f, 1.0f);
}

/* ---- Icons: simple shapes drawn in code ------------------------------------ */

#define SKIN_PI 3.14159265f

static void seg(float x0, float y0, float x1, float y1, float th, u32 c, float z) {
    C2D_DrawLine(x0, y0, c, x1, y1, c, th, z);
}

/* Flag on a pole with a dot at its foot: navigate. */
void skin_icon_route(float cx, float cy, float s, u32 col, float z) {
    float x = cx - s * 0.30f, top = cy - s * 0.50f;
    C2D_DrawRectSolid(x, top, z, 2.0f, s, col);
    C2D_DrawTriangle(x + 2.0f, top, col, x + 2.0f + s * 0.62f, top + s * 0.22f, col,
                     x + 2.0f, top + s * 0.46f, col, z);
    C2D_DrawRectSolid(x - 2.0f, top + s - 3.0f, z, 6.0f, 6.0f, col);
}

/* Half-dial with a needle: speed. */
void skin_icon_gauge(float cx, float cy, float r, u32 col, float z) {
    const int n = 12;
    float px = cx - r, py = cy;
    for (int i = 1; i <= n; i++) {
        float a = SKIN_PI + SKIN_PI * (float)i / (float)n;
        float x = cx + r * cosf(a), y = cy + r * sinf(a);
        seg(px, py, x, y, 2.0f, col, z);
        px = x;
        py = y;
    }
    float na = SKIN_PI + SKIN_PI * 0.70f;
    seg(cx, cy, cx + r * 0.80f * cosf(na), cy + r * 0.80f * sinf(na), 2.0f, col, z);
    C2D_DrawRectSolid(cx - 2.0f, cy - 2.0f, z, 4.0f, 4.0f, col);
}

/* Ring with a crosshair: follow the GPS position. */
void skin_icon_target(float cx, float cy, float r, u32 col, float z) {
    const int n = 24;
    float px = cx + r, py = cy;
    for (int i = 1; i <= n; i++) {
        float a = 2.0f * SKIN_PI * (float)i / (float)n;
        float x = cx + r * cosf(a), y = cy + r * sinf(a);
        seg(px, py, x, y, 2.0f, col, z);
        px = x;
        py = y;
    }
    seg(cx - r * 1.25f, cy, cx - r * 0.55f, cy, 2.0f, col, z);
    seg(cx + r * 0.55f, cy, cx + r * 1.25f, cy, 2.0f, col, z);
    seg(cx, cy - r * 1.25f, cx, cy - r * 0.55f, 2.0f, col, z);
    seg(cx, cy + r * 0.55f, cx, cy + r * 1.25f, 2.0f, col, z);
    C2D_DrawRectSolid(cx - 2.0f, cy - 2.0f, z, 4.0f, 4.0f, col);
}

/* Handset-shaped phone: connect the phone. */
void skin_icon_phone(float cx, float cy, float s, u32 col, float z) {
    C2D_DrawRectSolid(cx - s * 0.30f, cy - s * 0.50f, z, s * 0.60f, s, col);
    C2D_DrawRectSolid(cx - s * 0.22f, cy - s * 0.38f, z + 0.01f, s * 0.44f, s * 0.66f,
                      C2D_Color32f(0.03f, 0.07f, 0.20f, 1.0f));
    C2D_DrawRectSolid(cx - 2.0f, cy + s * 0.38f, z + 0.01f, 4.0f, 3.0f, col);
}

/* Three rows with bullets: the More menu. */
void skin_icon_list(float cx, float cy, float w, u32 col, float z) {
    for (int i = 0; i < 3; i++) {
        float y = cy - w * 0.36f + (float)i * w * 0.36f;
        C2D_DrawRectSolid(cx - w * 0.5f, y - 1.5f, z, 3.0f, 3.0f, col);
        C2D_DrawRectSolid(cx - w * 0.5f + 6.0f, y - 1.0f, z, w - 6.0f, 2.0f, col);
    }
}

/* Amber triangle with an exclamation mark: hazard marker. */
void skin_icon_warning(float cx, float cy, float s, float z) {
    u32 amber = C2D_Color32f(1.0f, 0.74f, 0.20f, 1.0f);
    u32 dark = C2D_Color32f(0.10f, 0.06f, 0.02f, 1.0f);
    C2D_DrawTriangle(cx, cy - s * 0.50f, amber, cx - s * 0.50f, cy + s * 0.42f, amber,
                     cx + s * 0.50f, cy + s * 0.42f, amber, z);
    C2D_DrawRectSolid(cx - 1.5f, cy - s * 0.20f, z + 0.01f, 3.0f, s * 0.30f, dark);
    C2D_DrawRectSolid(cx - 1.5f, cy + s * 0.18f, z + 0.01f, 3.0f, 3.0f, dark);
}

/* ---- Zoom strip -------------------------------------------------------------
 * Slim vertical control: "+" at the top, "-" at the bottom, a level box under
 * "+" (the caller prints the number there) and a short slider of ticks. */

#define ZOOM_CELL 22.0f
#define ZOOM_LABEL 16.0f
/* Above the Japanese navi base panel (depth 0.5), so it shows on both kinds of screen. */
#define ZOOM_Z 0.60f

void skin_draw_zoom_strip(float x, float y, float w, float h, int zoom, int zmin, int zmax) {
    const u32 white = C2D_Color32f(0.96f, 0.98f, 1.0f, 1.0f);
    const u32 cyan = C2D_Color32f(0.45f, 0.90f, 1.0f, 1.0f);
    const u32 dim = C2D_Color32f(0.25f, 0.33f, 0.45f, 1.0f);
    float cx = x + w * 0.5f;

    skin_draw_card(x, y, w, h, ZOOM_Z);
    skin_draw_button(x + 1.0f, y + 1.0f, w - 2.0f, ZOOM_CELL - 1.0f, SKIN_BTN_NORMAL, ZOOM_Z + 0.02f);
    skin_draw_button(x + 1.0f, y + h - ZOOM_CELL, w - 2.0f, ZOOM_CELL - 1.0f, SKIN_BTN_NORMAL, ZOOM_Z + 0.02f);
    C2D_DrawRectSolid(cx - 5.0f, y + ZOOM_CELL * 0.5f - 1.0f, ZOOM_Z + 0.03f, 10.0f, 2.0f, white);
    C2D_DrawRectSolid(cx - 1.0f, y + ZOOM_CELL * 0.5f - 5.0f, ZOOM_Z + 0.03f, 2.0f, 10.0f, white);
    C2D_DrawRectSolid(cx - 5.0f, y + h - ZOOM_CELL * 0.5f - 1.0f, ZOOM_Z + 0.03f, 10.0f, 2.0f, white);

    C2D_DrawRectSolid(x + 2.0f, y + ZOOM_CELL, ZOOM_Z + 0.03f, w - 4.0f, ZOOM_LABEL,
                      C2D_Color32f(0.01f, 0.02f, 0.06f, 0.9f));

    float top = y + ZOOM_CELL + ZOOM_LABEL + 3.0f;
    float bottom = y + h - ZOOM_CELL - 3.0f;
    int n = zmax - zmin;
    if (n < 1) n = 1;
    /* A bar that fills up to the current level: reads at any height. */
    float track_w = w * 0.3f;
    float cur = bottom - (float)(zoom - zmin) * (bottom - top) / (float)n;
    C2D_DrawRectSolid(cx - track_w * 0.5f, top, ZOOM_Z + 0.03f, track_w, bottom - top, dim);
    C2D_DrawRectSolid(cx - track_w * 0.5f, cur, ZOOM_Z + 0.04f, track_w, bottom - cur, cyan);
}

/* +1 when the "+" cell is touched, -1 for "-", 0 otherwise. */
int skin_zoom_strip_hit(float x, float y, float w, float h, int px, int py) {
    if ((float)px < x || (float)px >= x + w || (float)py < y || (float)py >= y + h) return 0;
    if ((float)py < y + ZOOM_CELL) return 1;
    if ((float)py >= y + h - ZOOM_CELL) return -1;
    return 0;
}

/* Head-unit tile: bevelled button with its icon at the left. The caller prints
 * the label at (x + 50, centre y - 9). */
void skin_draw_tile(float x, float y, float w, float h, SkinButtonState st, float z, SkinIcon icon) {
    u32 ink = (st == SKIN_BTN_PRESSED) ? C2D_Color32f(0.02f, 0.05f, 0.12f, 1.0f)
                                       : C2D_Color32f(0.85f, 0.95f, 1.0f, 1.0f);
    float cy = y + h * 0.5f;
    skin_draw_button(x, y, w, h, st, z);
    switch (icon) {
        case SKIN_ICON_ROUTE:  skin_icon_route(x + 26.0f, cy, 34.0f, ink, z + 0.02f); break;
        case SKIN_ICON_GAUGE:  skin_icon_gauge(x + 26.0f, cy + 6.0f, 15.0f, ink, z + 0.02f); break;
        case SKIN_ICON_TARGET: skin_icon_target(x + 26.0f, cy, 11.0f, ink, z + 0.02f); break;
        case SKIN_ICON_PHONE:  skin_icon_phone(x + 26.0f, cy, 30.0f, ink, z + 0.02f); break;
        case SKIN_ICON_LIST:   skin_icon_list(x + 26.0f, cy, 26.0f, ink, z + 0.02f); break;
        default: break;
    }
}
