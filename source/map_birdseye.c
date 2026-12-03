/*
 * map_birdseye.c  --  Tilted map with a horizon, drawn with citro3d.
 *
 * Why it's cheap enough for an Old 3DS: the vertex shader does the perspective
 * and the GPU does the clipping, so the ARM only works out about 30 tile corners,
 * up to 256 route points and a little sky. Depth testing is off and everything is
 * painted far to near, so no depth is written. None of this has been timed on a
 * console yet.
 *
 * The bands act as mipmaps. Tile textures have no mip levels and memory is fixed,
 * so distant ground uses tiles from further out. Band edges would show if the
 * distance were clear, which is what the haze is for, and the same haze hides
 * tiles stopping before the horizon.
 */

#include "map_birdseye.h"
#include "hw_budget.h"
#include "map_view.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEG_TO_RAD ((float)M_PI / 180.0f)

/* Camera. The field of view and the two screen rows set the pitch. The height
 * then follows from wanting 1:1 scale at the car, so tiles there stay sharp. */
#define FOV_Y_DEG      46.0f
#define SCREEN_W       400.0f
#define SCREEN_H       240.0f
#define SCALE_AT_CAR   1.0f
#define NEAR_Z         16.0f
#define FAR_Z          9000.0f

/* Eye depth where each band ends, doubling so texels stay about the same size
 * on screen. */
static const float g_band_end[BIRDSEYE_BANDS] = { 600.0f, 1200.0f, 2000.0f, 3000.0f };

/* How far from the car a band's tiles can be, as a multiple of its end depth. The
 * width of the view at that depth sets this. */
#define BAND_REACH_FACTOR 1.3f

#define HAZE_START 420.0f
#define HAZE_END   3000.0f

/* Heading changes */
#define TURN_RATE_DEG_S  120.0f
#define TURN_EASE_PER_S  6.0f

/* -------------------------------------------------------------------------
 * Geometry
 * ------------------------------------------------------------------------- */

void birdseye_camera_setup(BirdseyeCamera *cam, float heading_deg) {
    float h = heading_deg * DEG_TO_RAD;
    cam->sin_h = sinf(h);
    cam->cos_h = cosf(h);

    float half_fov = FOV_Y_DEG * 0.5f * DEG_TO_RAD;
    float focal = (SCREEN_H * 0.5f) / tanf(half_fov);    /* in screen pixels */

    float pitch = atan2f(SCREEN_H * 0.5f - BIRDSEYE_HORIZON_Y, focal);
    float below_axis = atan2f(BIRDSEYE_CAR_Y - SCREEN_H * 0.5f, focal);
    float down = pitch + below_axis;

    cam->sin_p = sinf(pitch);
    cam->cos_p = cosf(pitch);
    cam->height = (focal / SCALE_AT_CAR) * sinf(down) / cosf(below_axis);
    cam->back = cam->height / tanf(down);
    cam->near_z = NEAR_Z;
    cam->far_z = FAR_Z;
    cam->bottom_t = cam->height / tanf(pitch + half_fov) - cam->back;

    cam->fy = 1.0f / tanf(half_fov);
    cam->fx = cam->fy * (SCREEN_H / SCREEN_W);

    /* Forward and right on the ground, in world axes. */
    float fwd_x = cam->sin_h, fwd_y = -cam->cos_h;
    float right_x = cam->cos_h, right_y = cam->sin_h;

    float sp = cam->sin_p, cp = cam->cos_p;
    float z_mul = -cam->near_z / (cam->near_z - cam->far_z);
    float z_add = cam->far_z * cam->near_z / (cam->near_z - cam->far_z);
    float eye_w = cp * cam->back + sp * cam->height;

    /* Eye x is along right. Eye y is up the view. Eye depth is along the view.
     * The top screen is really a tall one on its side, so clip x takes eye y
     * and clip y takes minus eye x, the same turn citro3d's Tilt matrices do.
     * Depth runs from -w at the near plane to 0 at the far plane, as PICA wants. */
    cam->rows[0][0] = cam->fy * sp * fwd_x;
    cam->rows[0][1] = cam->fy * sp * fwd_y;
    cam->rows[0][2] = cam->fy * cp;
    cam->rows[0][3] = cam->fy * (sp * cam->back - cp * cam->height);

    cam->rows[1][0] = -cam->fx * right_x;
    cam->rows[1][1] = -cam->fx * right_y;
    cam->rows[1][2] = 0.0f;
    cam->rows[1][3] = 0.0f;

    cam->rows[2][0] = z_mul * cp * fwd_x;
    cam->rows[2][1] = z_mul * cp * fwd_y;
    cam->rows[2][2] = -z_mul * sp;
    cam->rows[2][3] = z_mul * eye_w + z_add;

    cam->rows[3][0] = cp * fwd_x;
    cam->rows[3][1] = cp * fwd_y;
    cam->rows[3][2] = -sp;
    cam->rows[3][3] = eye_w;
}

bool birdseye_project(const BirdseyeCamera *cam, float world_x, float world_y,
                      float *screen_x, float *screen_y) {
    const float (*m)[4] = cam->rows;
    float w = m[3][0] * world_x + m[3][1] * world_y + m[3][3];
    if (w <= cam->near_z) return false;

    float cx = m[0][0] * world_x + m[0][1] * world_y + m[0][3];
    float cy = m[1][0] * world_x + m[1][1] * world_y + m[1][3];

    /* Undo the sideways turn. */
    *screen_x = (1.0f - cy / w) * SCREEN_W * 0.5f;
    *screen_y = (1.0f - cx / w) * SCREEN_H * 0.5f;
    return true;
}

/* True if a tile can show in a depth range of the view. Tests its four corners
 * against the two sides of the view, the bottom of the screen and the two depths:
 * a tile with all corners beyond any one of those is out. It can let through the
 * odd tile that only passes near a corner of the view, never drop a visible one. */
static bool tile_in_band(const BirdseyeCamera *cam, float x0, float y0, float size,
                         float depth_from, float depth_to) {
    bool all_right = true, all_left = true, all_below = true;
    bool all_near = true, all_far = true;

    for (int i = 0; i < 4; i++) {
        float x = x0 + ((i & 1) ? size : 0.0f);
        float y = y0 + ((i & 2) ? size : 0.0f);

        float depth = cam->rows[3][0] * x + cam->rows[3][1] * y + cam->rows[3][3];
        float ahead = x * cam->sin_h - y * cam->cos_h;
        float across = x * cam->cos_h + y * cam->sin_h;
        float half_width = depth / cam->fx;

        if (across <= half_width) all_right = false;
        if (-across <= half_width) all_left = false;
        if (ahead >= cam->bottom_t) all_below = false;
        if (depth >= depth_from) all_near = false;
        if (depth <= depth_to) all_far = false;
    }
    return !(all_right || all_left || all_below || all_near || all_far);
}

static float tile_depth(const BirdseyeCamera *cam, const BirdseyeTile *t) {
    float half = t->size * 0.5f;
    return cam->rows[3][0] * (t->world_x + half) + cam->rows[3][1] * (t->world_y + half);
}

int birdseye_visible_tiles(const BirdseyeCamera *cam, double car_x, double car_y, int zoom,
                           BirdseyeTile *out, int max) {
    int count = 0;
    int car_ix = (int)floor(car_x), car_iy = (int)floor(car_y);

    /* Near band first, so a full list loses distance, never the ground under the
     * car. The order is turned round at the end for painting. */
    for (int band = 0; band < BIRDSEYE_BANDS && count < max; band++) {
        int band_zoom = zoom - band;
        if (band_zoom < 0) break;

        float size = (float)(MAP_TILE_SIZE << band);
        float depth_to = g_band_end[band];

        /* The band in front covers everything up to its end depth, however its
         * tile edges fall, so this one only has to take over from there. */
        float depth_from = (band == 0) ? 0.0f : g_band_end[band - 1];

        /* All the tiles this band could touch. Depth bounds the distance in any
         * direction once the width of the view is allowed for. */
        int reach = (int)((depth_to * BAND_REACH_FACTOR) / size) + 1;
        int shift = 8 + band;
        int center_x = car_ix >> shift;     /* arithmetic shift, so it floors */
        int center_y = car_iy >> shift;
        int max_tile = 1 << band_zoom;

        int start = count;
        for (int ty = center_y - reach; ty <= center_y + reach; ty++) {
            if (ty < 0 || ty >= max_tile) continue;
            for (int tx = center_x - reach; tx <= center_x + reach; tx++) {
                if (tx < 0 || tx >= max_tile) continue;

                float wx = (float)((double)tx * (double)size - car_x);
                float wy = (float)((double)ty * (double)size - car_y);
                if (!tile_in_band(cam, wx, wy, size, depth_from, depth_to)) continue;

                if (count == max) break;
                out[count].x = tx;
                out[count].y = ty;
                out[count].zoom = band_zoom;
                out[count].band = band;
                out[count].world_x = wx;
                out[count].world_y = wy;
                out[count].size = size;
                count++;
            }
        }

        /* Nearest first within the band, for the same reason. */
        for (int i = start + 1; i < count; i++) {
            BirdseyeTile key = out[i];
            float key_depth = tile_depth(cam, &key);
            int j = i - 1;
            while (j >= start && tile_depth(cam, &out[j]) > key_depth) {
                out[j + 1] = out[j];
                j--;
            }
            out[j + 1] = key;
        }
    }

    /* Far first: painting in order lays each band over the coarser one under it,
     * and requests are served newest first, so the car's tiles come in first. */
    for (int i = 0, j = count - 1; i < j; i++, j--) {
        BirdseyeTile swap = out[i];
        out[i] = out[j];
        out[j] = swap;
    }
    return count;
}

float birdseye_turn_towards(float current_deg, float target_deg, float dt_s) {
    float diff = fmodf(target_deg - current_deg, 360.0f);
    if (diff > 180.0f) diff -= 360.0f;
    if (diff < -180.0f) diff += 360.0f;

    float step = diff * (1.0f - expf(-TURN_EASE_PER_S * dt_s));
    float limit = TURN_RATE_DEG_S * dt_s;
    if (step > limit) step = limit;
    if (step < -limit) step = -limit;

    float result = fmodf(current_deg + step, 360.0f);
    return (result < 0.0f) ? result + 360.0f : result;
}

int birdseye_zoom_for_speed(float speed_mps) {
    if (speed_mps > 25.0f) return 14;   /* over 90 km/h */
    if (speed_mps > 16.0f) return 15;   /* over 58 km/h */
    if (speed_mps > 8.0f)  return 16;
    return 17;
}

float birdseye_metres_per_pixel(double lat, int zoom) {
    const double earth_circumference_m = 40075016.686;
    double m = earth_circumference_m * cos(lat * M_PI / 180.0) / (double)(MAP_TILE_SIZE << zoom);
    return (float)m / SCALE_AT_CAR;
}

/* -------------------------------------------------------------------------
 * GPU. Left out of the PC tests, which only exercise the geometry above.
 * ------------------------------------------------------------------------- */
#ifndef BIRDSEYE_NO_GPU

#include <3ds.h>
#include <citro3d.h>
#include <citro2d.h>
#include "map_tiles.h"
#include "map_birdseye_shbin.h"

typedef struct {
    float x, y, z;
    float u, v;
    u8    r, g, b, a;
} Vertex;

/* The most one frame can use: tiles 4 each, 256 route points twice over at 2
 * each, and the sky. Vertices are only read while the frame is drawn, and only
 * one frame is ever in flight, so one buffer is enough. */
#define MAX_VERTICES 2400
#define BIRDSEYE_MAX_TILES_OLD 24

#define RIDGE_STEPS   40
#define RIDGE_SAMPLES 128
#define STAR_COUNT    28

#define ROUTE_MAX_DRAWN   256
#define ROUTE_REACH_PX    5200.0f
#define ROUTE_HALF_WIDTH  5.0f
#define ROUTE_CASING      2.4f
#define ROUTE_WIDEN_DEPTH 520.0f

typedef struct { u8 r, g, b; } Rgb;

/* Sky stops top to horizon, then the far hills, the near hills, haze and bare
 * ground. Day is the clean blue these units favoured, night a deep navy. */
typedef struct {
    Rgb sky_top, sky_mid, sky_low;
    Rgb ridge_far, ridge_near;
    Rgb haze;
    Rgb ground, grid;
    Rgb route, route_casing;
    Rgb car, car_edge;
} Palette;

static const Palette g_day = {
    { 0x2A, 0x6F, 0xD0 }, { 0x6C, 0xA8, 0xEC }, { 0xC4, 0xDF, 0xF6 },
    { 0x8E, 0xAE, 0xD2 }, { 0x5C, 0x8C, 0x84 },
    { 0xDD, 0xEA, 0xF4 },
    { 0xE9, 0xE6, 0xDC }, { 0xA4, 0xB0, 0xBC },
    { 0x12, 0x5C, 0xF0 }, { 0xFF, 0xFF, 0xFF },
    { 0xF0, 0x3A, 0x1E }, { 0xFF, 0xFF, 0xFF },
};

static const Palette g_night = {
    { 0x04, 0x08, 0x20 }, { 0x0A, 0x14, 0x3C }, { 0x20, 0x30, 0x62 },
    { 0x12, 0x1C, 0x40 }, { 0x0A, 0x10, 0x28 },
    { 0x1C, 0x2A, 0x56 },
    { 0x10, 0x18, 0x30 }, { 0x24, 0x34, 0x60 },
    { 0x00, 0xE0, 0xF0 }, { 0x00, 0x30, 0x60 },
    { 0xFF, 0x8C, 0x1E }, { 0xFF, 0xF0, 0xD0 },
};

static DVLB_s *g_dvlb = NULL;
static shaderProgram_s g_program;
static C3D_AttrInfo g_attr;
static C3D_BufInfo g_buf;
static Vertex *g_vbo = NULL;
static int g_used = 0;
static int g_loc_projection = -1;
static int g_loc_haze = -1;
static C3D_Mtx g_sky_matrix;
static float g_ridge[2][RIDGE_SAMPLES];
static BirdseyeStats g_stats;
static bool g_ready = false;

bool map_birdseye_init(void) {
    if (g_ready) return true;

    g_dvlb = DVLB_ParseFile((u32 *)map_birdseye_shbin, map_birdseye_shbin_size);
    if (!g_dvlb) return false;

    shaderProgramInit(&g_program);
    shaderProgramSetVsh(&g_program, &g_dvlb->DVLE[0]);
    g_loc_projection = shaderInstanceGetUniformLocation(g_program.vertexShader, "projection");
    g_loc_haze = shaderInstanceGetUniformLocation(g_program.vertexShader, "haze");

    g_vbo = (Vertex *)linearAlloc(sizeof(Vertex) * MAX_VERTICES);
    if (!g_vbo) {
        map_birdseye_exit();
        return false;
    }

    AttrInfo_Init(&g_attr);
    AttrInfo_AddLoader(&g_attr, 0, GPU_FLOAT, 3);
    AttrInfo_AddLoader(&g_attr, 1, GPU_FLOAT, 2);
    AttrInfo_AddLoader(&g_attr, 2, GPU_UNSIGNED_BYTE, 4);
    BufInfo_Init(&g_buf);
    BufInfo_Add(&g_buf, g_vbo, sizeof(Vertex), 3, 0x210);

    /* Screen pixels, y down, for the sky. */
    Mtx_OrthoTilt(&g_sky_matrix, 0.0f, SCREEN_W, SCREEN_H, 0.0f, 0.0f, 1.0f, true);

    /* Hills all the way round the compass, so sums of whole sine waves, which
     * join up at north. Fixed numbers, so the same hills stay on the same bearing. */
    for (int i = 0; i < RIDGE_SAMPLES; i++) {
        float a = (float)i / RIDGE_SAMPLES * 2.0f * (float)M_PI;
        g_ridge[0][i] = 9.0f + 3.2f * sinf(3.0f * a + 0.4f) + 2.2f * sinf(7.0f * a + 1.1f) +
                        1.2f * sinf(13.0f * a + 2.0f) + 0.6f * sinf(29.0f * a);
        g_ridge[1][i] = 4.5f + 2.0f * sinf(5.0f * a + 2.6f) + 1.3f * sinf(11.0f * a + 0.2f) +
                        0.7f * sinf(23.0f * a + 1.5f);
    }

    g_ready = true;
    return true;
}

void map_birdseye_exit(void) {
    if (g_vbo) linearFree(g_vbo);
    g_vbo = NULL;
    if (g_dvlb) {
        shaderProgramFree(&g_program);
        DVLB_Free(g_dvlb);
    }
    g_dvlb = NULL;
    g_ready = false;
}

const BirdseyeStats *map_birdseye_stats(void) { return &g_stats; }

static inline Vertex *put(float x, float y, float z, float u, float v, Rgb c) {
    Vertex *out = &g_vbo[g_used++];
    out->x = x; out->y = y; out->z = z;
    out->u = u; out->v = v;
    out->r = c.r; out->g = c.g; out->b = c.b; out->a = 0xFF;
    return out;
}

static inline bool room_for(int count) {
    return g_used + count <= MAX_VERTICES;
}

/* Starts a strip, or adds nothing if the buffer is out of room. */
static void draw_strip(int first) {
    if (g_used - first >= 3) C3D_DrawArrays(GPU_TRIANGLE_STRIP, first, g_used - first);
}

static void put_quad_solid(float x0, float y0, float x1, float y1, Rgb top, Rgb bottom) {
    if (!room_for(4)) return;
    int first = g_used;
    put(x0, y0, 0.0f, 0.0f, 0.0f, top);
    put(x1, y0, 0.0f, 0.0f, 0.0f, top);
    put(x0, y1, 0.0f, 0.0f, 0.0f, bottom);
    put(x1, y1, 0.0f, 0.0f, 0.0f, bottom);
    draw_strip(first);
}

/* The first stages choose the colour and the last one fades it into the haze by
 * vertex alpha. The output alpha stays 1, so citro2d's default blending leaves
 * everything opaque. Stages left unused pass through. */
#define TEV_HAZE_STAGE 4
#define TEV_STAGES     6

static void tev_stage_alpha_one(C3D_TexEnv *env) {
    C3D_TexEnvSrc(env, C3D_Alpha, GPU_CONSTANT, 0, 0);
    C3D_TexEnvFunc(env, C3D_Alpha, GPU_REPLACE);
    C3D_TexEnvColor(env, 0xFFFFFFFF);
}

static void tev_solid(void) {
    C3D_TexEnv *env = C3D_GetTexEnv(0);
    C3D_TexEnvInit(env);
    C3D_TexEnvSrc(env, C3D_RGB, GPU_PRIMARY_COLOR, 0, 0);
    C3D_TexEnvFunc(env, C3D_RGB, GPU_REPLACE);
    tev_stage_alpha_one(env);
    for (int i = 1; i < TEV_HAZE_STAGE; i++) C3D_TexEnvInit(C3D_GetTexEnv(i));
}

static void tev_tile_day(void) {
    C3D_TexEnv *env = C3D_GetTexEnv(0);
    C3D_TexEnvInit(env);
    C3D_TexEnvSrc(env, C3D_RGB, GPU_TEXTURE0, 0, 0);
    C3D_TexEnvFunc(env, C3D_RGB, GPU_REPLACE);
    tev_stage_alpha_one(env);
    for (int i = 1; i < TEV_HAZE_STAGE; i++) C3D_TexEnvInit(C3D_GetTexEnv(i));
}

/* Keeps a stage's alpha coming from the stage before. */
static C3D_TexEnv *tev_stage_rgb(int id) {
    C3D_TexEnv *env = C3D_GetTexEnv(id);
    C3D_TexEnvInit(env);
    C3D_TexEnvSrc(env, C3D_Alpha, GPU_PREVIOUS, 0, 0);
    C3D_TexEnvFunc(env, C3D_Alpha, GPU_REPLACE);
    return env;
}

/* Turns a pale day tile into a night map without touching the tile cache. Dimming
 * alone loses the roads, because OSM land and minor roads are almost the same
 * pale colour, so this picks them apart by channel:
 *
 *   Red minus blue is high only on warm colours, the main roads. The small amount
 *   left on land and buildings is taken off, and what remains glows amber.
 *   One minus red is high on what isn't pale land: water, parks, buildings and
 *   road edges, which become shades of night blue. Land stays nearly black.
 *
 * Colours are 0xAABBGGRR. */
static void tev_tile_night(void) {
    C3D_TexEnv *env = C3D_GetTexEnv(0);
    C3D_TexEnvInit(env);
    C3D_TexEnvSrc(env, C3D_RGB, GPU_TEXTURE0, GPU_TEXTURE0, 0);
    C3D_TexEnvOpRgb(env, GPU_TEVOP_RGB_SRC_R, GPU_TEVOP_RGB_SRC_B, GPU_TEVOP_RGB_SRC_COLOR);
    C3D_TexEnvFunc(env, C3D_RGB, GPU_SUBTRACT);
    C3D_TexEnvScale(env, C3D_RGB, GPU_TEVSCALE_2);
    tev_stage_alpha_one(env);

    env = tev_stage_rgb(1);
    C3D_TexEnvSrc(env, C3D_RGB, GPU_PREVIOUS, GPU_CONSTANT, 0);
    C3D_TexEnvFunc(env, C3D_RGB, GPU_SUBTRACT);
    C3D_TexEnvColor(env, 0xFF2C2C2C);       /* land and buildings fall below this */
    C3D_TexEnvScale(env, C3D_RGB, GPU_TEVSCALE_2);

    env = tev_stage_rgb(2);
    C3D_TexEnvSrc(env, C3D_RGB, GPU_PREVIOUS, GPU_CONSTANT, 0);
    C3D_TexEnvFunc(env, C3D_RGB, GPU_MODULATE);
    C3D_TexEnvColor(env, 0xFF2070D8);       /* amber */

    env = tev_stage_rgb(3);
    C3D_TexEnvSrc(env, C3D_RGB, GPU_TEXTURE0, GPU_CONSTANT, GPU_PREVIOUS);
    C3D_TexEnvOpRgb(env, GPU_TEVOP_RGB_ONE_MINUS_SRC_R, GPU_TEVOP_RGB_SRC_COLOR, GPU_TEVOP_RGB_SRC_COLOR);
    C3D_TexEnvFunc(env, C3D_RGB, GPU_MULTIPLY_ADD);
    C3D_TexEnvColor(env, 0xFFE0805C);       /* night blue */
}

static void tev_haze(Rgb haze) {
    C3D_TexEnv *env = C3D_GetTexEnv(TEV_HAZE_STAGE);
    C3D_TexEnvInit(env);
    C3D_TexEnvSrc(env, C3D_RGB, GPU_PREVIOUS, GPU_CONSTANT, GPU_PRIMARY_COLOR);
    C3D_TexEnvOpRgb(env, GPU_TEVOP_RGB_SRC_COLOR, GPU_TEVOP_RGB_SRC_COLOR, GPU_TEVOP_RGB_SRC_ALPHA);
    C3D_TexEnvFunc(env, C3D_RGB, GPU_INTERPOLATE);
    C3D_TexEnvSrc(env, C3D_Alpha, GPU_PREVIOUS, 0, 0);
    C3D_TexEnvFunc(env, C3D_Alpha, GPU_REPLACE);
    C3D_TexEnvColor(env, 0xFF000000u | ((u32)haze.b << 16) | ((u32)haze.g << 8) | haze.r);
}

static Rgb mix(Rgb a, Rgb b, float t) {
    Rgb out = {
        (u8)((float)a.r + ((float)b.r - (float)a.r) * t),
        (u8)((float)a.g + ((float)b.g - (float)a.g) * t),
        (u8)((float)a.b + ((float)b.b - (float)a.b) * t),
    };
    return out;
}

/* A line of hills above the horizon, sliding sideways as the car turns. */
static void draw_ridge(const float *heights, float heading_deg, float lift, Rgb color, Rgb foot) {
    if (!room_for((RIDGE_STEPS + 1) * 2)) return;

    const float px_per_degree = SCREEN_W / 74.0f;   /* roughly the view's width */
    const float base = BIRDSEYE_HORIZON_Y + 1.0f;
    float left_deg = heading_deg - 0.5f * SCREEN_W / px_per_degree;
    int first = g_used;

    for (int i = 0; i <= RIDGE_STEPS; i++) {
        float x = SCREEN_W * (float)i / RIDGE_STEPS;
        float deg = left_deg + x / px_per_degree;
        float s = fmodf(deg, 360.0f);
        if (s < 0.0f) s += 360.0f;

        float pos = s / 360.0f * RIDGE_SAMPLES;
        int a = (int)pos;
        float t = pos - (float)a;
        float h = heights[a % RIDGE_SAMPLES] * (1.0f - t) + heights[(a + 1) % RIDGE_SAMPLES] * t;

        put(x, base - h * lift, 0.0f, 0.0f, 0.0f, color);
        put(x, base, 0.0f, 0.0f, 0.0f, foot);
    }
    draw_strip(first);
}

static void draw_stars(Rgb color) {
    /* Same stars every frame: a small multiplicative hash of the index. */
    for (int i = 0; i < STAR_COUNT && room_for(4); i++) {
        u32 hash = (u32)(i + 1) * 2654435761u;
        float x = (float)(hash % 400);
        float y = (float)((hash >> 12) % (u32)(BIRDSEYE_HORIZON_Y - 8));
        put_quad_solid(x, y, x + 1.0f, y + 1.0f, color, color);
    }
}

static void draw_sky(const Palette *p, float heading_deg, bool night) {
    C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, g_loc_projection, &g_sky_matrix);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_haze, 0.0f, 1.0f, 0.0f, 0.0f);

    float mid = BIRDSEYE_HORIZON_Y * 0.55f;
    float bottom = BIRDSEYE_HORIZON_Y + 14.0f;      /* runs under the far ground */
    put_quad_solid(0.0f, 0.0f, SCREEN_W, mid, p->sky_top, p->sky_mid);
    put_quad_solid(0.0f, mid, SCREEN_W, BIRDSEYE_HORIZON_Y, p->sky_mid, p->sky_low);

    if (night) {
        Rgb star = { 0xD0, 0xD8, 0xFF };
        draw_stars(star);
    }

    draw_ridge(g_ridge[0], heading_deg, 1.0f, p->ridge_far, mix(p->ridge_far, p->haze, 0.6f));
    draw_ridge(g_ridge[1], heading_deg, 1.0f, p->ridge_near, mix(p->ridge_near, p->haze, 0.5f));
    put_quad_solid(0.0f, BIRDSEYE_HORIZON_Y, SCREEN_W, bottom, p->haze, p->haze);
}

/* Bare ground under the tiles, with a survey grid, so a missing tile looks like a
 * map with no detail rather than a hole. */
static void draw_ground(const BirdseyeCamera *cam, const Palette *p, double car_x, double car_y) {
    const float reach = 6400.0f;
    float fwd_x = cam->sin_h, fwd_y = -cam->cos_h;
    float right_x = cam->cos_h, right_y = cam->sin_h;
    float near_t = cam->bottom_t - 64.0f;

    if (room_for(4)) {
        int first = g_used;
        float near_w = 400.0f, far_w = reach * 1.4f;
        put(fwd_x * near_t - right_x * near_w, fwd_y * near_t - right_y * near_w, 0.0f, 0.0f, 0.0f, p->ground);
        put(fwd_x * near_t + right_x * near_w, fwd_y * near_t + right_y * near_w, 0.0f, 0.0f, 0.0f, p->ground);
        put(fwd_x * reach - right_x * far_w, fwd_y * reach - right_y * far_w, 0.0f, 0.0f, 0.0f, p->ground);
        put(fwd_x * reach + right_x * far_w, fwd_y * reach + right_y * far_w, 0.0f, 0.0f, 0.0f, p->ground);
        draw_strip(first);
    }

    /* Lines one tile apart, only as far as tiles reach near the car. */
    const float step = MAP_TILE_SIZE;
    const float half = 1.3f, extent = 1100.0f;
    float ox = (float)fmod(car_x, (double)step);
    float oy = (float)fmod(car_y, (double)step);

    for (int i = -4; i <= 4; i++) {
        float x = (float)i * step - ox;
        float y = (float)i * step - oy;
        put_quad_solid(x - half, -extent, x + half, extent, p->grid, p->grid);
        put_quad_solid(-extent, y - half, extent, y + half, p->grid, p->grid);
    }
}

static void draw_tiles(const BirdseyeCamera *cam, const BirdseyeView *view, double car_x, double car_y,
                       const Palette *p) {
    /* Old 3DS draws half as many ground tiles: the haze hides the far ones anyway,
     * and each tile is a texture bind and a draw on a 268 MHz core. */
    int tile_cap = hw_is_new3ds() ? BIRDSEYE_MAX_TILES : BIRDSEYE_MAX_TILES_OLD;
    BirdseyeTile tiles[BIRDSEYE_MAX_TILES];
    int count = birdseye_visible_tiles(cam, car_x, car_y, view->zoom, tiles, tile_cap);

    /* A point a little ahead of the car. Anything queued far from it is stale. */
    float ahead = 160.0f;
    double view_x = car_x + (double)(cam->sin_h * ahead);
    double view_y = car_y - (double)(cam->cos_h * ahead);
    int far_zoom = view->zoom - (BIRDSEYE_BANDS - 1);
    if (far_zoom < 0) far_zoom = 0;
    map_tiles_view_begin(view->zoom, far_zoom, (int)(view_x / MAP_TILE_SIZE), (int)(view_y / MAP_TILE_SIZE));

    if (view->night) tev_tile_night();
    else tev_tile_day();

    for (int i = 0; i < count; i++) {
        const BirdseyeTile *t = &tiles[i];

        MapTileSample sample;
        bool have = map_tiles_sample(t->x, t->y, t->zoom, BIRDSEYE_BANDS - 1, &sample);

        if (!have || sample.levels_up > 0) {
            if (map_tiles_request(t->x, t->y, t->zoom)) g_stats.requests++;
        }
        if (!have) {
            g_stats.tiles_missing++;
            continue;
        }
        if (!room_for(4)) break;

        float x0 = t->world_x, y0 = t->world_y;
        float x1 = x0 + t->size, y1 = y0 + t->size;
        Rgb white = { 0xFF, 0xFF, 0xFF };

        int first = g_used;
        put(x0, y0, 0.0f, sample.u0, sample.v0, white);
        put(x1, y0, 0.0f, sample.u1, sample.v0, white);
        put(x0, y1, 0.0f, sample.u0, sample.v1, white);
        put(x1, y1, 0.0f, sample.u1, sample.v1, white);

        C3D_TexBind(0, sample.tex);
        draw_strip(first);

        g_stats.tiles_drawn++;
        if (sample.levels_up == 0) g_stats.tiles_exact++;
    }
}

/* Route points that matter, relative to the car, thinned with distance. */
static int collect_route(const BirdseyeView *view, double car_x, double car_y, float *xs, float *ys) {
    const Route *r = view->route;
    int shift = ROUTE_PIXEL_ZOOM - view->zoom;
    float scale = 1.0f / (float)(1 << shift);
    int32_t origin_x, origin_y;
    int count = 0;

    /* Worked out at route resolution, not at the near zoom, or the line would
     * shake against the car as the position moves. */
    double to_route = (double)(1 << shift);
    origin_x = (int32_t)(car_x * to_route);
    origin_y = (int32_t)(car_y * to_route);

    /* The line starts at the car, whatever GPS noise does to the snapped point. */
    xs[0] = 0.0f;
    ys[0] = 0.0f;
    count = 1;

    float last_x = xs[0], last_y = ys[0];
    float travelled = 0.0f;

    for (int i = view->route_segment + 1; i < r->point_count && count < ROUTE_MAX_DRAWN; i++) {
        float x = (float)(r->pixel_x[i] - origin_x) * scale;
        float y = (float)(r->pixel_y[i] - origin_y) * scale;
        float dx = x - last_x, dy = y - last_y;
        float gap = sqrtf(dx * dx + dy * dy);

        /* Points this close together can't change the line at this distance.
         * The last point is always kept: it's the destination. */
        float distance = fabsf(x) + fabsf(y);
        bool last = (i == r->point_count - 1);
        if (gap < 3.0f + distance * 0.02f && !last) continue;

        xs[count] = x;
        ys[count] = y;
        count++;
        last_x = x;
        last_y = y;
        travelled += gap;
        if (travelled > ROUTE_REACH_PX) break;
    }
    return count;
}

/* A ribbon on the ground. Width grows with distance so the line stays readable
 * near the horizon, where a true width would shrink to nothing. */
static void draw_ribbon(const BirdseyeCamera *cam, const float *xs, const float *ys, int count,
                        float half_width, Rgb color) {
    if (count < 2 || !room_for(count * 2)) return;

    int first = g_used;
    for (int i = 0; i < count; i++) {
        int prev = (i > 0) ? i - 1 : i;
        int next = (i + 1 < count) ? i + 1 : i;

        float ax = xs[i] - xs[prev], ay = ys[i] - ys[prev];
        float bx = xs[next] - xs[i], by = ys[next] - ys[i];
        float alen = sqrtf(ax * ax + ay * ay);
        float blen = sqrtf(bx * bx + by * by);
        if (alen > 0.0f) { ax /= alen; ay /= alen; }
        if (blen > 0.0f) { bx /= blen; by /= blen; }

        /* Mitre at a corner: the sum of the two directions, stretched so the
         * width across each leg stays right. Sharp corners are capped. */
        float tx = ax + bx, ty = ay + by;
        float tlen = sqrtf(tx * tx + ty * ty);
        if (tlen < 0.001f) { tx = -ay; ty = ax; tlen = 1.0f; }
        tx /= tlen;
        ty /= tlen;
        float along = tx * (blen > 0.0f ? bx : ax) + ty * (blen > 0.0f ? by : ay);
        float mitre = (along > 0.5f) ? 1.0f / along : 2.0f;

        float depth = cam->rows[3][0] * xs[i] + cam->rows[3][1] * ys[i] + cam->rows[3][3];
        if (depth < 0.0f) depth = 0.0f;
        float w = half_width * (1.0f + depth / ROUTE_WIDEN_DEPTH) * mitre;

        put(xs[i] + ty * w, ys[i] - tx * w, 0.0f, 0.0f, 0.0f, color);
        put(xs[i] - ty * w, ys[i] + tx * w, 0.0f, 0.0f, 0.0f, color);
    }
    draw_strip(first);
}

static void draw_route(const BirdseyeCamera *cam, const BirdseyeView *view, double car_x, double car_y,
                       const Palette *p) {
    if (!view->route || view->route->point_count < 2) return;

    static float xs[ROUTE_MAX_DRAWN], ys[ROUTE_MAX_DRAWN];
    int count = collect_route(view, car_x, car_y, xs, ys);

    g_stats.route_points = count;
    draw_ribbon(cam, xs, ys, count, ROUTE_HALF_WIDTH + ROUTE_CASING, p->route_casing);
    draw_ribbon(cam, xs, ys, count, ROUTE_HALF_WIDTH, p->route);
}

/* The car: an arrowhead lying on the map, pointing where the car points. */
static void draw_car(const BirdseyeCamera *cam, const Palette *p) {
    if (!room_for(16)) return;

    float fwd_x = cam->sin_h, fwd_y = -cam->cos_h;
    float right_x = cam->cos_h, right_y = cam->sin_h;

    /* Forward, right, in world pixels. A long dart reads as a dart once the
     * perspective has squashed it. */
    static const float outline[4][2] = {
        { 34.0f, 0.0f }, { -18.0f, 19.0f }, { -9.0f, 0.0f }, { -18.0f, -19.0f },
    };
    static const float body[4][2] = {
        { 26.0f, 0.0f }, { -13.0f, 14.0f }, { -6.0f, 0.0f }, { -13.0f, -14.0f },
    };
    static const int strip[] = { 1, 2, 0, 3 };

    int first = g_used;
    for (int i = 0; i < 4; i++) {
        const float *c = outline[strip[i]];
        put(fwd_x * c[0] + right_x * c[1], fwd_y * c[0] + right_y * c[1], 0.0f, 0.0f, 0.0f, p->car_edge);
    }
    draw_strip(first);

    first = g_used;
    for (int i = 0; i < 4; i++) {
        const float *c = body[strip[i]];
        put(fwd_x * c[0] + right_x * c[1], fwd_y * c[0] + right_y * c[1], 0.0f, 0.0f, 0.0f, p->car);
    }
    draw_strip(first);
}

static void upload_camera(const BirdseyeCamera *cam) {
    C3D_Mtx m;
    for (int i = 0; i < 4; i++) {
        m.r[i].x = cam->rows[i][0];
        m.r[i].y = cam->rows[i][1];
        m.r[i].z = cam->rows[i][2];
        m.r[i].w = cam->rows[i][3];
    }
    C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, g_loc_projection, &m);

    /* 1 at HAZE_START, 0 at HAZE_END, as a straight line in depth. */
    float scale = -1.0f / (HAZE_END - HAZE_START);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_haze, scale, 1.0f - scale * HAZE_START, 0.0f, 0.0f);
}

void map_birdseye_render(const BirdseyeView *view) {
    if (!g_ready || !view) return;

    /* Whatever citro2d has batched goes first. */
    C2D_Flush();

    memset(&g_stats, 0, sizeof(g_stats));
    g_used = 0;

    const Palette *p = view->night ? &g_night : &g_day;

    BirdseyeCamera cam;
    birdseye_camera_setup(&cam, view->heading_deg);

    int car_px, car_py;
    lat_lon_to_pixel(view->lat, view->lon, view->zoom, &car_px, &car_py);
    double car_x = car_px, car_y = car_py;

    C3D_BindProgram(&g_program);
    C3D_SetAttrInfo(&g_attr);
    C3D_SetBufInfo(&g_buf);

    /* Painted in order, far to near. */
    C3D_DepthTest(false, GPU_ALWAYS, GPU_WRITE_COLOR);
    C3D_CullFace(GPU_CULL_NONE);

    /* citro2d keeps its fade in the last stages, which must not touch the map. */
    for (int i = 0; i < TEV_STAGES; i++) C3D_TexEnvInit(C3D_GetTexEnv(i));
    tev_solid();
    tev_haze(p->haze);
    draw_sky(p, view->heading_deg, view->night);

    upload_camera(&cam);
    draw_ground(&cam, p, car_x, car_y);
    draw_tiles(&cam, view, car_x, car_y, p);

    tev_solid();
    draw_route(&cam, view, car_x, car_y, p);
    draw_car(&cam, p);

    g_stats.vertices = g_used;

    /* The GPU reads this memory directly, past the ARM's data cache. */
    GSPGPU_FlushDataCache(g_vbo, (u32)(sizeof(Vertex) * (size_t)g_used));

    /* C2D_Prepare restores the program, buffers, depth and culling, and rebuilds
     * the stages it uses as it draws. Nothing else should inherit these. */
    for (int i = 0; i < TEV_STAGES; i++) C3D_TexEnvInit(C3D_GetTexEnv(i));
}

#endif /* BIRDSEYE_NO_GPU */
