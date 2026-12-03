/*
 * map3d_geom.c  --  Triangles for the 3D vector map. Design notes and the
 * assumption values are in include/map3d_geom.h. Standard C only, so the same
 * code runs on the 3DS and in tests/host.
 */

#include "map3d_geom.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define M3_MAX_RING      256   /* larger footprints get walls but no roof */
#define M3_MAX_CELLS     (MAP3D_CELLS_PER_SIDE * MAP3D_CELLS_PER_SIDE)
#define M3_SNAP_M        0.001f
#define M3_ROAD_MIN_SEG_M 0.5f   /* road points closer than this are merged */
#define M3_PI            3.14159265358979323846
#define M3_CAR_BODY_LIFT_M 0.15f

/* Road markings, in metres. Lines are wide enough to read from a car's eye
 * height at street distances. The edge line's centre sits this far inside the
 * kerb. Centre and lane dashes are 4 m on and 8 m off. */
#define M3_EDGE_W_M      0.3f
#define M3_EDGE_INSET_M  0.3f
#define M3_CENTRE_W_M    0.25f
#define M3_DASH_M        4.0f
#define M3_GAP_M         8.0f

typedef struct { float x, y; } P2;
typedef struct { float x, y, z; } V3;
typedef struct { uint8_t r, g, b; } Col;

/* Day colours. Night is a tint applied in the shader, so there is one set of
 * geometry for both.
 *
 * Asphalt is a flat dark grey well below the ground's value, so every road
 * reads against the light ground. Bigger roads are darker, so the motorway is
 * the darkest. Markings are white. The map has no data that says a line is
 * yellow (the tags this code reads don't carry it), so none is drawn yellow. */
static const Col C_GROUND     = { 0xE4, 0xE0, 0xD6 };
static const Col C_MOTORWAY   = { 0x4A, 0x4F, 0x57 };
static const Col C_TRUNK      = { 0x53, 0x58, 0x60 };
static const Col C_PRIMARY    = { 0x5C, 0x61, 0x69 };
static const Col C_SECONDARY  = { 0x64, 0x69, 0x71 };
static const Col C_TERTIARY   = { 0x6C, 0x71, 0x79 };
static const Col C_RESIDENT   = { 0x75, 0x7A, 0x82 };
static const Col C_SERVICE    = { 0x84, 0x89, 0x90 };
static const Col C_LINK       = { 0x58, 0x5D, 0x65 };
static const Col C_WHITE      = { 0xFA, 0xFA, 0xF5 };
static const Col C_WALL       = { 0xD8, 0xD0, 0xC0 };
static const Col C_ROOF       = { 0xEE, 0xEA, 0xE0 };
static const Col C_ROUTE      = { 0x1F, 0x7F, 0xFF };
static const Col C_CAR_EDGE   = { 0xFF, 0xFF, 0xFF };
static const Col C_CAR_BODY   = { 0xE0, 0x1E, 0x1E };

/* Assumed widths when lanes are unknown, by GeoRoadClass order. */
static const float g_class_width_m[GEO_ROAD_CLASS_COUNT] = {
    14.0f,  /* MOTORWAY */
    12.0f,  /* TRUNK */
    10.5f,  /* PRIMARY */
    8.5f,   /* SECONDARY */
    7.5f,   /* TERTIARY */
    6.5f,   /* RESIDENTIAL */
    4.5f,   /* SERVICE */
    7.0f,   /* LINK */
    6.0f,   /* OTHER */
};

static Col class_colour(int road_class)
{
    switch (road_class) {
    case GEO_ROAD_MOTORWAY:    return C_MOTORWAY;
    case GEO_ROAD_TRUNK:       return C_TRUNK;
    case GEO_ROAD_PRIMARY:     return C_PRIMARY;
    case GEO_ROAD_SECONDARY:   return C_SECONDARY;
    case GEO_ROAD_TERTIARY:    return C_TERTIARY;
    case GEO_ROAD_RESIDENTIAL: return C_RESIDENT;
    case GEO_ROAD_SERVICE:     return C_SERVICE;
    case GEO_ROAD_LINK:        return C_LINK;
    default:                   return C_RESIDENT;
    }
}

static int clamp_class(int road_class)
{
    return (road_class >= 0 && road_class < GEO_ROAD_CLASS_COUNT) ? road_class : GEO_ROAD_OTHER;
}

float map3d_class_width_m(int road_class)
{
    return g_class_width_m[clamp_class(road_class)];
}

float map3d_road_width_m(const GeoRoad *road)
{
    int lanes = road->lanes;
    if (lanes <= 0 && road->lanes_forward > 0 && road->lanes_backward > 0)
        lanes = road->lanes_forward + road->lanes_backward;

    float w = (lanes > 0) ? (float)lanes * MAP3D_LANE_WIDTH_M
                          : map3d_class_width_m(road->road_class);
    if (road->flags & GEO_FLAG_DIRECTIONAL)
        w *= 0.5f;          /* one direction of a two-way road */
    return w;
}

float map3d_building_height_m(const GeoBuilding *b, float footprint_m2, uint8_t *source_out)
{
    float h;
    uint8_t src;
    if (b->height_dm > 0) {
        h = b->height_dm / 10.0f;
        src = 0;
    } else if (b->levels > 0) {
        h = (float)b->levels * MAP3D_LEVEL_HEIGHT_M;
        src = 1;
    } else {
        /* Assumption: footprint size as a proxy for storeys. Houses are one or two,
         * mid-size blocks three, larger ones four. */
        if (footprint_m2 < 60.0f)        h = 6.0f;
        else if (footprint_m2 < 250.0f)  h = 9.0f;
        else                             h = 12.0f;
        src = 2;
    }
    if (h > MAP3D_MAX_HEIGHT_M) h = MAP3D_MAX_HEIGHT_M;
    if (source_out) *source_out = src;
    return h;
}

float map3d_ring_area_m2(const GeoPt *pts, int n)
{
    if (n < 3) return 0.0f;
    double a = 0.0;
    for (int i = 0; i < n; i++) {
        const GeoPt *p = &pts[i], *q = &pts[(i + 1) % n];
        a += (double)p->x * (double)q->y - (double)q->x * (double)p->y;
    }
    return (float)(fabs(a) * 0.5);
}

/* ---- mesh storage -------------------------------------------------------- */

void map3d_mesh_init(Map3DMesh *m)
{
    memset(m, 0, sizeof *m);
}

void map3d_mesh_clear(Map3DMesh *m)
{
    m->count = 0;
    m->range_count = 0;
    m->failed = false;
}

void map3d_mesh_free(Map3DMesh *m)
{
    free(m->verts);
    free(m->ranges);
    map3d_mesh_init(m);
}

static bool reserve_verts(Map3DMesh *m, uint32_t extra)
{
    if (m->failed) return false;
    if (m->count + extra <= m->cap) return true;
    uint32_t cap = m->cap ? m->cap : 4096;
    while (cap < m->count + extra) {
        if (cap > (1u << 26)) { m->failed = true; return false; }
        cap *= 2;
    }
    Map3DVertex *nv = (Map3DVertex *)realloc(m->verts, (size_t)cap * sizeof *nv);
    if (!nv) { m->failed = true; return false; }
    m->verts = nv;
    m->cap = cap;
    return true;
}

static void put_tri(Map3DMesh *m, V3 a, V3 b, V3 c, Col col)
{
    if (!reserve_verts(m, 3)) return;
    const V3 v[3] = { a, b, c };
    for (int i = 0; i < 3; i++) {
        Map3DVertex *o = &m->verts[m->count++];
        o->x = v[i].x; o->y = v[i].y; o->z = v[i].z;
        o->r = col.r; o->g = col.g; o->b = col.b; o->a = 0xFF;
    }
}

/* Records a range over the vertices emitted since first, with bounds. */
static void add_range(Map3DMesh *m, uint32_t first, Map3DPart part, uint8_t detail)
{
    if (m->failed || m->count <= first) return;
    if (m->range_count == m->range_cap) {
        uint32_t cap = m->range_cap ? m->range_cap * 2 : 64;
        Map3DRange *nr = (Map3DRange *)realloc(m->ranges, (size_t)cap * sizeof *nr);
        if (!nr) { m->failed = true; return; }
        m->ranges = nr;
        m->range_cap = cap;
    }
    Map3DRange *r = &m->ranges[m->range_count++];
    r->first = first;
    r->count = m->count - first;
    r->min_x = r->max_x = m->verts[first].x;
    r->min_y = r->max_y = m->verts[first].y;
    r->max_z = m->verts[first].z;
    for (uint32_t i = first; i < m->count; i++) {
        const Map3DVertex *v = &m->verts[i];
        if (v->x < r->min_x) r->min_x = v->x;
        if (v->x > r->max_x) r->max_x = v->x;
        if (v->y < r->min_y) r->min_y = v->y;
        if (v->y > r->max_y) r->max_y = v->y;
        if (v->z > r->max_z) r->max_z = v->z;
    }
    r->part = (uint8_t)part;
    r->detail = detail;
}

/* ---- ribbons ------------------------------------------------------------- */

/* Copies a polyline without repeated points. Returns the new count. */
static int dedupe(const GeoPt *in, int n, P2 *out)
{
    int k = 0;
    for (int i = 0; i < n; i++) {
        if (!isfinite(in[i].x) || !isfinite(in[i].y)) continue;
        if (k > 0) {
            float dx = in[i].x - out[k - 1].x, dy = in[i].y - out[k - 1].y;
            if (dx * dx + dy * dy < M3_SNAP_M * M3_SNAP_M) continue;
        }
        out[k].x = in[i].x;
        out[k].y = in[i].y;
        k++;
    }
    return k;
}

/* A flat or elevated ribbon. The centre line is offset by off (positive to the
 * left of travel), the ribbon is hw either side of it, and dz lifts it. Joins
 * use the bisector of the two segment normals, with the miter capped at twice
 * the half width. Winding: the top faces up, so normals have z > 0. */
static void ribbon(Map3DMesh *m, const P2 *p, const float *z, int n,
                   float off, float hw, float dz, Col col)
{
    if (n < 2 || hw <= 0.0f || m->failed) return;

    float *snx = (float *)malloc(sizeof(float) * (size_t)(n - 1) * 2);
    if (!snx) { m->failed = true; return; }
    float *sny = snx + (n - 1);

    for (int i = 0; i < n - 1; i++) {
        float dx = p[i + 1].x - p[i].x, dy = p[i + 1].y - p[i].y;
        float len = sqrtf(dx * dx + dy * dy);
        if (len < M3_SNAP_M) { snx[i] = 0.0f; sny[i] = 0.0f; continue; }
        snx[i] = -dy / len;     /* left normal */
        sny[i] = dx / len;
    }

    V3 *L = (V3 *)malloc(sizeof(V3) * (size_t)n * 2);
    if (!L) { free(snx); m->failed = true; return; }
    V3 *R = L + n;

    for (int i = 0; i < n; i++) {
        float mx, my, s = 1.0f;
        if (i == 0) {
            mx = snx[0]; my = sny[0];
        } else if (i == n - 1) {
            mx = snx[n - 2]; my = sny[n - 2];
        } else {
            float sx = snx[i - 1] + snx[i], sy = sny[i - 1] + sny[i];
            float len = sqrtf(sx * sx + sy * sy);
            if (len < 1e-6f) {
                mx = snx[i]; my = sny[i];
            } else {
                mx = sx / len; my = sy / len;
                float cosh = mx * snx[i] + my * sny[i];
                s = 1.0f / (cosh < 0.5f ? 0.5f : cosh);
                if (s > 2.0f) s = 2.0f;
            }
        }
        float zi = z ? z[i] : 0.0f;
        zi += dz;
        float a = (off + hw) * s, b = (off - hw) * s;
        L[i].x = p[i].x + mx * a; L[i].y = p[i].y + my * a; L[i].z = zi;
        R[i].x = p[i].x + mx * b; R[i].y = p[i].y + my * b; R[i].z = zi;
    }

    for (int i = 0; i < n - 1; i++) {
        put_tri(m, L[i], R[i], L[i + 1], col);
        put_tri(m, R[i], R[i + 1], L[i + 1], col);
    }
    free(L);
    free(snx);
}

/* Position on a polyline, at distance at along it. Advances *seg, which only
 * moves forward, so a walk along the line stays linear. */
static void sample_at(const P2 *p, const float *z, const float *s, int n, int *seg,
                      float at, P2 *out, float *zout)
{
    while (*seg < n - 2 && s[*seg + 1] < at) (*seg)++;
    int i = *seg;
    float len = s[i + 1] - s[i];
    float t = len > 0.0f ? (at - s[i]) / len : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    out->x = p[i].x + (p[i + 1].x - p[i].x) * t;
    out->y = p[i].y + (p[i + 1].y - p[i].y) * t;
    *zout = z ? z[i] + (z[i + 1] - z[i]) * t : 0.0f;
}

/* The same ribbon as ribbon(), broken into dashes: dash metres on, gap metres
 * off, starting at the first point. Each dash follows the curve of the line. */
static void dashed_ribbon(Map3DMesh *m, const P2 *p, const float *z, int n,
                          float off, float hw, float dz, Col col, float dash, float gap)
{
    if (n < 2 || hw <= 0.0f || m->failed) return;

    float *s = (float *)malloc(sizeof(float) * (size_t)n);
    P2 *dp = (P2 *)malloc(sizeof(P2) * (size_t)(n + 2));
    float *dzv = (float *)malloc(sizeof(float) * (size_t)(n + 2));
    if (!s || !dp || !dzv) {
        free(s); free(dp); free(dzv);
        m->failed = true;
        return;
    }

    s[0] = 0.0f;
    for (int i = 1; i < n; i++) {
        float dx = p[i].x - p[i - 1].x, dy = p[i].y - p[i - 1].y;
        s[i] = s[i - 1] + sqrtf(dx * dx + dy * dy);
    }
    float total = s[n - 1];
    float period = dash + gap;
    int seg = 0;

    for (float start = 0.0f; start < total; start += period) {
        float end = start + dash;
        if (end > total) end = total;
        if (end - start < 0.05f) continue;

        /* Points closer than a millimetre to the last one are skipped, so no
         * zero-length segment reaches ribbon(). */
        int k = 0;
        float last = start;
        sample_at(p, z, s, n, &seg, start, &dp[k], &dzv[k]);
        k++;
        for (int i = seg + 1; i < n && s[i] < end; i++) {
            if (s[i] - last < 1e-3f) continue;
            dp[k] = p[i];
            dzv[k] = z ? z[i] : 0.0f;
            last = s[i];
            k++;
        }
        if (end - last > 1e-3f) {
            sample_at(p, z, s, n, &seg, end, &dp[k], &dzv[k]);
            k++;
        }

        if (k >= 2) ribbon(m, dp, dzv, k, off, hw, dz, col);
    }

    free(s);
    free(dp);
    free(dzv);
}

/* Shared per-road prep: deduped points and bridge elevation along the way. */
typedef struct {
    P2    *pts;
    float *z;
    int    n;
} Polyline;

/* Removes points where the way doubles back on itself (a turn of more than about
 * 160 degrees). Such a spike folds the ribbon over, and the folded triangles
 * face the wrong way, so the GPU would drop them. Stack based: the new point
 * pops the last one while that one is a reversal. */
static void remove_spikes(P2 *p, int *n)
{
    int k = 0;
    for (int i = 0; i < *n; i++) {
        while (k >= 2) {
            float ax = p[k - 1].x - p[k - 2].x, ay = p[k - 1].y - p[k - 2].y;
            float bx = p[i].x - p[k - 1].x,     by = p[i].y - p[k - 1].y;
            float la = sqrtf(ax * ax + ay * ay), lb = sqrtf(bx * bx + by * by);
            if (la < M3_SNAP_M || lb < M3_SNAP_M) break;
            if ((ax * bx + ay * by) / (la * lb) < -0.94f) k--;
            else break;
        }
        p[k++] = p[i];
    }
    *n = k;
}

/* Drops points closer than min_m to the last kept point. Very short segments
 * have unreliable directions, so their joins can fold. */
static void thin(P2 *p, int *n, float min_m)
{
    if (*n < 2) return;
    int k = 1;
    for (int i = 1; i < *n - 1; i++) {
        float dx = p[i].x - p[k - 1].x, dy = p[i].y - p[k - 1].y;
        if (dx * dx + dy * dy >= min_m * min_m) p[k++] = p[i];
    }
    /* Always keep the last point, even if it is close: it is where the way ends. */
    float dx = p[*n - 1].x - p[k - 1].x, dy = p[*n - 1].y - p[k - 1].y;
    if (dx * dx + dy * dy > M3_SNAP_M * M3_SNAP_M) p[k++] = p[*n - 1];
    else if (k >= 2) p[k - 1] = p[*n - 1];
    *n = k;
}

/* Bridges are sampled at this spacing so the ramp at each end has vertices to
 * follow. A way with two points would otherwise be flat at zero. */
#define M3_BRIDGE_SAMPLE_M 5.0f

/* Inserts points so no segment is longer than step. Replaces *pts on success. */
static bool densify(P2 **pts, int *n, float step)
{
    int m = *n;
    int extra = 0;
    for (int i = 0; i < m - 1; i++) {
        float dx = (*pts)[i + 1].x - (*pts)[i].x, dy = (*pts)[i + 1].y - (*pts)[i].y;
        float len = sqrtf(dx * dx + dy * dy);
        extra += (int)ceilf(len / step) - 1;
    }
    if (extra <= 0) return true;
    P2 *out = (P2 *)malloc(sizeof(P2) * (size_t)(m + extra));
    if (!out) return false;
    int k = 0;
    for (int i = 0; i < m - 1; i++) {
        P2 a = (*pts)[i], b = (*pts)[i + 1];
        float dx = b.x - a.x, dy = b.y - a.y;
        float len = sqrtf(dx * dx + dy * dy);
        int pieces = (int)ceilf(len / step);
        if (pieces < 1) pieces = 1;
        for (int j = 0; j < pieces; j++) {
            float t = (float)j / (float)pieces;
            out[k].x = a.x + dx * t;
            out[k].y = a.y + dy * t;
            k++;
        }
    }
    out[k++] = (*pts)[m - 1];
    free(*pts);
    *pts = out;
    *n = k;
    return true;
}

/* Douglas-Peucker: drops points that lie within tol_m of the line through the kept
 * neighbours. The first and last points stay. Iterative, so a long way cannot
 * overflow the worker's stack. If memory runs short the line is left as it is. */
static void simplify_line(P2 *p, int *n, float tol_m)
{
    int m = *n;
    if (m < 3 || tol_m <= 0.0f) return;
    uint8_t *keep = (uint8_t *)calloc((size_t)m, 1);
    int *stack = (int *)malloc(sizeof(int) * 2 * (size_t)m);
    if (!keep || !stack) { free(keep); free(stack); return; }
    int sp = 0;
    keep[0] = 1; keep[m - 1] = 1;
    stack[sp++] = 0; stack[sp++] = m - 1;
    while (sp > 0) {
        int hi = stack[--sp], lo = stack[--sp];
        float ax = p[lo].x, ay = p[lo].y;
        float dx = p[hi].x - ax, dy = p[hi].y - ay;
        float len = sqrtf(dx * dx + dy * dy);
        float worst = -1.0f;
        int wi = -1;
        for (int i = lo + 1; i < hi; i++) {
            float px = p[i].x - ax, py = p[i].y - ay;
            float d = len < M3_SNAP_M ? sqrtf(px * px + py * py) : fabsf(px * dy - py * dx) / len;
            if (d > worst) { worst = d; wi = i; }
        }
        if (wi >= 0 && worst > tol_m) {
            keep[wi] = 1;
            stack[sp++] = lo; stack[sp++] = wi;
            stack[sp++] = wi; stack[sp++] = hi;
        }
    }
    int k = 0;
    for (int i = 0; i < m; i++)
        if (keep[i]) p[k++] = p[i];
    *n = k;
    free(keep);
    free(stack);
}

static bool prepare_road(const GeoTile *tile, const GeoRoad *r, float simplify_m, Polyline *pl)
{
    pl->pts = NULL; pl->z = NULL; pl->n = 0;
    if (r->pt_count < 2 || (uint64_t)r->first_pt + r->pt_count > tile->pt_count) return false;
    pl->pts = (P2 *)malloc(sizeof(P2) * r->pt_count);
    if (!pl->pts) return false;
    int n = dedupe(&tile->pts[r->first_pt], r->pt_count, pl->pts);
    remove_spikes(pl->pts, &n);
    thin(pl->pts, &n, M3_ROAD_MIN_SEG_M);
    remove_spikes(pl->pts, &n);
    simplify_line(pl->pts, &n, simplify_m);
    if (n < 2) { free(pl->pts); pl->pts = NULL; return false; }
    if ((r->flags & GEO_FLAG_BRIDGE) && !(r->flags & GEO_FLAG_TUNNEL)) {
        if (!densify(&pl->pts, &n, M3_BRIDGE_SAMPLE_M)) { free(pl->pts); pl->pts = NULL; return false; }
    }
    pl->n = n;
    return true;
}

/* Elevation of a bridge along its length: the deck height, ramping up from zero
 * over MAP3D_RAMP_LENGTH_M at each end of the way. */
static float *bridge_profile(const P2 *p, int n, float height)
{
    float *z = (float *)malloc(sizeof(float) * (size_t)n);
    if (!z) return NULL;
    float total = 0.0f;
    float *s = (float *)malloc(sizeof(float) * (size_t)n);
    if (!s) { free(z); return NULL; }
    s[0] = 0.0f;
    for (int i = 1; i < n; i++) {
        float dx = p[i].x - p[i - 1].x, dy = p[i].y - p[i - 1].y;
        total += sqrtf(dx * dx + dy * dy);
        s[i] = total;
    }
    for (int i = 0; i < n; i++) {
        float t = 1.0f;
        float a = s[i] / MAP3D_RAMP_LENGTH_M;
        float b = (total - s[i]) / MAP3D_RAMP_LENGTH_M;
        if (a < t) t = a;
        if (b < t) t = b;
        if (t < 0.0f) t = 0.0f;
        z[i] = height * t;
    }
    free(s);
    return z;
}

/* ---- buildings ----------------------------------------------------------- */

static bool point_in_tri(P2 q, P2 a, P2 b, P2 c)
{
    const float eps = 1e-4f;
    float d1 = (b.x - a.x) * (q.y - a.y) - (b.y - a.y) * (q.x - a.x);
    float d2 = (c.x - b.x) * (q.y - b.y) - (c.y - b.y) * (q.x - b.x);
    float d3 = (a.x - c.x) * (q.y - c.y) - (a.y - c.y) * (q.x - c.x);
    return d1 >= -eps && d2 >= -eps && d3 >= -eps;
}

/* Ear clipping for a counter-clockwise simple polygon. tri gets 3 * (n - 2)
 * indices. Returns false if no ear can be found, e.g. a degenerate ring. */
static bool triangulate_ccw(const P2 *p, int n, int *tri)
{
    int idx[M3_MAX_RING];
    int remaining = n, out = 0;
    for (int i = 0; i < n; i++) idx[i] = i;

    while (remaining > 3) {
        bool found = false;
        for (int k = 0; k < remaining; k++) {
            int i0 = idx[(k + remaining - 1) % remaining];
            int i1 = idx[k];
            int i2 = idx[(k + 1) % remaining];
            P2 a = p[i0], b = p[i1], c = p[i2];
            float cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
            if (cross <= 1e-6f) continue;     /* reflex or flat */

            bool ear = true;
            for (int j = 0; j < remaining && ear; j++) {
                int v = idx[j];
                if (v == i0 || v == i1 || v == i2) continue;
                if (point_in_tri(p[v], a, b, c)) ear = false;
            }
            if (!ear) continue;

            tri[out * 3 + 0] = i0;
            tri[out * 3 + 1] = i1;
            tri[out * 3 + 2] = i2;
            out++;
            for (int j = k; j < remaining - 1; j++) idx[j] = idx[j + 1];
            remaining--;
            found = true;
            break;
        }
        if (!found) return false;
    }
    tri[out * 3 + 0] = idx[0];
    tri[out * 3 + 1] = idx[1];
    tri[out * 3 + 2] = idx[2];
    return true;
}

/* Walls and roof of one extruded footprint. The ring must be counter-clockwise
 * and simple. Walls face out; the roof, if triangulated, faces up. */
static void extrude(Map3DMesh *m, const P2 *ring, int n, float h, Col wall, Col roof,
                    bool *roof_failed)
{
    for (int i = 0; i < n; i++) {
        P2 a = ring[i], b = ring[(i + 1) % n];
        float dx = b.x - a.x, dy = b.y - a.y;
        float len = sqrtf(dx * dx + dy * dy);
        if (len < M3_SNAP_M) continue;
        /* Outward normal of a CCW ring is the right-hand side: (dy, -dx). */
        float ny = -dx / len;
        float shade = 0.82f + 0.18f * fabsf(ny);     /* north and south faces lighter */
        Col c = { (uint8_t)(wall.r * shade), (uint8_t)(wall.g * shade), (uint8_t)(wall.b * shade) };
        V3 a0 = { a.x, a.y, 0.0f }, b0 = { b.x, b.y, 0.0f };
        V3 a1 = { a.x, a.y, h },    b1 = { b.x, b.y, h };
        put_tri(m, a0, b0, b1, c);
        put_tri(m, a0, b1, a1, c);
    }

    if (n < 3 || n > M3_MAX_RING) { if (roof_failed) *roof_failed = true; return; }
    int tri[3 * (M3_MAX_RING - 2)];
    if (!triangulate_ccw(ring, n, tri)) { if (roof_failed) *roof_failed = true; return; }
    for (int t = 0; t < n - 2; t++) {
        V3 v[3];
        for (int k = 0; k < 3; k++) {
            const P2 *q = &ring[tri[t * 3 + k]];
            v[k].x = q->x; v[k].y = q->y; v[k].z = h;
        }
        put_tri(m, v[0], v[1], v[2], roof);
    }
}

/* Footprint as a counter-clockwise ring with no repeated points. Returns false
 * if it's too short or the indices are out of range. *ring is allocated. */
static bool building_ring(const GeoTile *tile, const GeoBuilding *b, P2 **ring, int *n_out)
{
    *ring = NULL;
    *n_out = 0;
    if (b->pt_count < 3 || b->pt_count > 4096) return false;
    if ((uint64_t)b->first_pt + b->pt_count > tile->pt_count) return false;

    P2 *r = (P2 *)malloc(sizeof(P2) * b->pt_count);
    if (!r) return false;
    int n = dedupe(&tile->pts[b->first_pt], b->pt_count, r);
    /* Closed rings sometimes repeat the first point. */
    if (n > 3 && fabsf(r[0].x - r[n - 1].x) < M3_SNAP_M && fabsf(r[0].y - r[n - 1].y) < M3_SNAP_M)
        n--;
    if (n < 3) { free(r); return false; }

    double a2 = 0.0;
    for (int k = 0; k < n; k++) {
        const P2 *p = &r[k], *q = &r[(k + 1) % n];
        a2 += (double)p->x * q->y - (double)q->x * p->y;
    }
    if (a2 < 0.0) {
        for (int lo = 0, hi = n - 1; lo < hi; lo++, hi--) {
            P2 t = r[lo]; r[lo] = r[hi]; r[hi] = t;
        }
    }
    *ring = r;
    *n_out = n;
    return true;
}

static float ring_area(const P2 *r, int n)
{
    double a = 0.0;
    for (int k = 0; k < n; k++) {
        const P2 *p = &r[k], *q = &r[(k + 1) % n];
        a += (double)p->x * q->y - (double)q->x * p->y;
    }
    return (float)(fabs(a) * 0.5);
}

static int clamp_cell(int c)
{
    if (c < 0) return 0;
    if (c >= MAP3D_CELLS_PER_SIDE) return MAP3D_CELLS_PER_SIDE - 1;
    return c;
}

/* ---- tile ---------------------------------------------------------------- */

static bool tile_ok(const GeoTile *tile)
{
    return tile && (tile->pt_count == 0 || tile->pts) &&
           (tile->road_count == 0 || tile->roads) &&
           (tile->building_count == 0 || tile->buildings);
}

bool map3d_geom_tile(const GeoTile *tile, Map3DMesh *out, Map3DBuildStats *stats)
{
    static const Map3DGeomOpts full = { 0.0f, 0.0f };
    return map3d_geom_tile_opts(tile, out, stats, &full);
}

bool map3d_geom_tile_opts(const GeoTile *tile, Map3DMesh *out, Map3DBuildStats *stats,
                          const Map3DGeomOpts *opts)
{
    Map3DBuildStats dummy;
    if (!stats) stats = &dummy;
    memset(stats, 0, sizeof *stats);
    map3d_mesh_clear(out);
    if (!out || !tile_ok(tile) || !opts) { if (out) out->failed = true; return false; }

    /* Ground: one quad for the whole tile. */
    uint32_t first = out->count;
    float W = tile->width_m > 0.0f ? tile->width_m : 0.0f;
    float H = tile->height_m > 0.0f ? tile->height_m : 0.0f;
    if (W > 0.0f && H > 0.0f) {
        V3 a = { 0.0f, 0.0f, MAP3D_GROUND_Z_M }, b = { W, 0.0f, MAP3D_GROUND_Z_M };
        V3 c = { W, H, MAP3D_GROUND_Z_M },       d = { 0.0f, H, MAP3D_GROUND_Z_M };
        put_tri(out, a, b, c, C_GROUND);
        put_tri(out, a, c, d, C_GROUND);
        add_range(out, first, MAP3D_PART_GROUND, MAP3D_DETAIL_ALWAYS);
    }

    /* Roads, all of them in one range, then markings in another. The second pass
    * repeats the preparation so that each part stays contiguous in memory. */
    first = out->count;
    for (uint32_t i = 0; i < tile->road_count; i++) {
        const GeoRoad *r = &tile->roads[i];
        if (r->flags & GEO_FLAG_TUNNEL) { stats->tunnels_skipped++; continue; }
        Polyline pl;
        if (!prepare_road(tile, r, opts->simplify_m, &pl)) continue;

        float width = map3d_road_width_m(r);
        bool half = (r->flags & GEO_FLAG_DIRECTIONAL) != 0;
        bool bridge = (r->flags & GEO_FLAG_BRIDGE) != 0;
        float *z = NULL;
        if (bridge) {
            float deck = MAP3D_LAYER_HEIGHT_M * (float)(r->layer >= 1 ? r->layer : 1);
            z = bridge_profile(pl.pts, pl.n, deck);
            stats->bridges++;
        }
        Col col = class_colour(clamp_class(r->road_class));
        if (half) {
            /* Right-hand traffic: a one-way half sits in the right half of its road. */
            ribbon(out, pl.pts, z, pl.n, -width * 0.5f, width * 0.5f, 0.0f, col);
        } else {
            ribbon(out, pl.pts, z, pl.n, 0.0f, width * 0.5f, 0.0f, col);
        }
        stats->roads++;
        free(z);
        free(pl.pts);
    }
    add_range(out, first, MAP3D_PART_ROAD, MAP3D_DETAIL_ALWAYS);

    first = out->count;
    for (uint32_t i = 0; i < tile->road_count; i++) {
        const GeoRoad *r = &tile->roads[i];
        if (r->flags & (GEO_FLAG_TUNNEL | GEO_FLAG_DIRECTIONAL)) continue;
        int cls = clamp_class(r->road_class);
        bool two_way = !(r->flags & GEO_FLAG_ONEWAY);
        bool edges = (cls == GEO_ROAD_MOTORWAY || cls == GEO_ROAD_TRUNK || cls == GEO_ROAD_PRIMARY);
        bool centre = two_way &&
                      (cls == GEO_ROAD_PRIMARY || cls == GEO_ROAD_SECONDARY || cls == GEO_ROAD_TERTIARY ||
                       cls == GEO_ROAD_TRUNK);
        /* Dashes between the lanes of a two-way road with four or more lanes. */
        int dividers = 0;
        if (two_way && r->lanes >= 4) dividers = (r->lanes / 2) - 1;
        if (!edges && !centre && dividers == 0) continue;

        Polyline pl;
        if (!prepare_road(tile, r, opts->simplify_m, &pl)) continue;
        float width = map3d_road_width_m(r);
        float *z = NULL;
        if (r->flags & GEO_FLAG_BRIDGE) {
            z = bridge_profile(pl.pts, pl.n, MAP3D_LAYER_HEIGHT_M * (float)(r->layer >= 1 ? r->layer : 1));
        }
        if (edges) {
            /* Solid white edge lines, inside each kerb. */
            float off = width * 0.5f - M3_EDGE_INSET_M;
            ribbon(out, pl.pts, z, pl.n,  off, M3_EDGE_W_M * 0.5f, MAP3D_MARK_LIFT_M, C_WHITE);
            ribbon(out, pl.pts, z, pl.n, -off, M3_EDGE_W_M * 0.5f, MAP3D_MARK_LIFT_M, C_WHITE);
            stats->markings += 2;
        }
        if (centre) {
            dashed_ribbon(out, pl.pts, z, pl.n, 0.0f, M3_CENTRE_W_M * 0.5f, MAP3D_MARK_LIFT_M,
                          C_WHITE, M3_DASH_M, M3_GAP_M);
            stats->markings++;
        }
        for (int d = 1; d <= dividers; d++) {
            float off = (float)d * MAP3D_LANE_WIDTH_M;
            dashed_ribbon(out, pl.pts, z, pl.n,  off, M3_CENTRE_W_M * 0.5f, MAP3D_MARK_LIFT_M,
                          C_WHITE, M3_DASH_M, M3_GAP_M);
            dashed_ribbon(out, pl.pts, z, pl.n, -off, M3_CENTRE_W_M * 0.5f, MAP3D_MARK_LIFT_M,
                          C_WHITE, M3_DASH_M, M3_GAP_M);
            stats->markings += 2;
        }
        free(z);
        free(pl.pts);
    }
    add_range(out, first, MAP3D_PART_MARK, MAP3D_DETAIL_NEAR);

    /* Buildings, grouped by cell and by size. Each group is one range. Each
     * footprint is classified once, then the groups are emitted in turn. */
    const int groups = M3_MAX_CELLS * 2;
    uint8_t *group_of = (uint8_t *)malloc(tile->building_count ? tile->building_count : 1);
    if (!group_of) { out->failed = true; return false; }
    for (uint32_t i = 0; i < tile->building_count; i++) {
        group_of[i] = 0xFF;   /* not drawn */
        const GeoBuilding *b = &tile->buildings[i];
        P2 *ring = NULL;
        int n = 0;
        if (!building_ring(tile, b, &ring, &n)) { stats->dropped++; continue; }
        float area = ring_area(ring, n);
        if (area < 1.0f || area < opts->min_building_m2) { free(ring); stats->dropped++; continue; }
        double cx = 0.0, cy = 0.0;
        for (int k = 0; k < n; k++) { cx += ring[k].x; cy += ring[k].y; }
        int ci = clamp_cell((int)floor((cx / n) / MAP3D_CELL_M));
        int cj = clamp_cell((int)floor((cy / n) / MAP3D_CELL_M));
        int big = area >= MAP3D_BIG_FOOTPRINT_M2 ? 1 : 0;
        group_of[i] = (uint8_t)((cj * MAP3D_CELLS_PER_SIDE + ci) * 2 + big);
        free(ring);
    }

    for (int g = 0; g < groups && !out->failed; g++) {
        int big = g & 1;
        first = out->count;
        for (uint32_t i = 0; i < tile->building_count; i++) {
            if (group_of[i] != g) continue;
            P2 *ring = NULL;
            int n = 0;
            if (!building_ring(tile, &tile->buildings[i], &ring, &n)) continue;
            float area = ring_area(ring, n);

            uint8_t src = 0;
            float h = map3d_building_height_m(&tile->buildings[i], area, &src);
            if (src == 0) stats->buildings_height_data++;
            else if (src == 1) stats->buildings_height_levels++;
            else stats->buildings_height_default++;

            bool roof_failed = false;
            extrude(out, ring, n, h, C_WALL, C_ROOF, &roof_failed);
            if (roof_failed) stats->roofs_failed++;
            stats->buildings++;
            free(ring);
        }
        if (out->count > first)
            add_range(out, first, MAP3D_PART_BUILDING, big ? MAP3D_DETAIL_ALWAYS : MAP3D_DETAIL_NEAR);
    }
    free(group_of);

    return !out->failed;
}

/* ---- route ---------------------------------------------------------------- */

bool map3d_geom_route(const float *xs, const float *ys, int n, float z, Map3DMesh *out)
{
    map3d_mesh_clear(out);
    if (!out || n < 2 || !xs || !ys) { if (out) out->failed = true; return false; }

    P2 *p = (P2 *)malloc(sizeof(P2) * (size_t)n);
    if (!p) { out->failed = true; return false; }
    int k = 0;
    for (int i = 0; i < n; i++) {
        if (!isfinite(xs[i]) || !isfinite(ys[i])) continue;
        if (k > 0) {
            float dx = xs[i] - p[k - 1].x, dy = ys[i] - p[k - 1].y;
            if (dx * dx + dy * dy < M3_SNAP_M * M3_SNAP_M) continue;
        }
        p[k].x = xs[i];
        p[k].y = ys[i];
        k++;
    }

    uint32_t first = out->count;
    ribbon(out, p, NULL, k, 0.0f, MAP3D_ROUTE_WIDTH_M * 0.5f, z + MAP3D_ROUTE_LIFT_M, C_ROUTE);
    add_range(out, first, MAP3D_PART_ROUTE, MAP3D_DETAIL_ALWAYS);
    free(p);
    return !out->failed;
}

/* ---- car marker ------------------------------------------------------------ */

/* A triangle in the plane of a flat shape, wound so its normal points up. */
static void put_tri_up(Map3DMesh *m, V3 a, V3 b, V3 c, Col col)
{
    float cz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    if (cz < 0.0f) { V3 t = b; b = c; c = t; }
    put_tri(m, a, b, c, col);
}

bool map3d_geom_car(float heading_deg, float lift_m, Map3DMesh *out)
{
    map3d_mesh_clear(out);
    if (!out) return false;

    /* Local shape: a is forward, b is right, in units of the car length L. The
     * outline is a dart with its notch at the back; the body is a smaller dart
     * inside it, so the white reads as an edge. */
    const float L = MAP3D_CAR_LENGTH_M;
    static const float outline[4][2] = { { 0.50f, 0.0f }, { -0.53f, 0.56f }, { -0.27f, 0.0f }, { -0.53f, -0.56f } };
    static const float body[4][2]    = { { 0.40f, 0.0f }, { -0.40f, 0.43f }, { -0.20f, 0.0f }, { -0.40f, -0.43f } };

    const float h = heading_deg * (float)(M3_PI / 180.0);
    const float fx = sinf(h), fy = cosf(h);      /* forward, east and north */
    const float rx = cosf(h), ry = -sinf(h);     /* right */

    /* Each dart is two triangles: tip, left corner, notch and tip, notch, right corner. */
    for (int pass = 0; pass < 2; pass++) {
        const float (*sh)[2] = pass == 0 ? outline : body;
        const Col col = pass == 0 ? C_CAR_EDGE : C_CAR_BODY;
        V3 p[4];
        for (int i = 0; i < 4; i++) {
            float a = sh[i][0] * L, b = sh[i][1] * L;
            p[i].x = fx * a + rx * b;
            p[i].y = fy * a + ry * b;
            /* The body sits a little above the edge, or the depth test hides it. */
            p[i].z = lift_m + (pass == 1 ? M3_CAR_BODY_LIFT_M : 0.0f);
        }
        /* p[0] tip, p[1] left, p[2] notch, p[3] right. */
        put_tri_up(out, p[0], p[1], p[2], col);
        put_tri_up(out, p[0], p[2], p[3], col);
    }
    add_range(out, 0, MAP3D_PART_CAR, MAP3D_DETAIL_ALWAYS);
    return !out->failed;
}

/* ---- detail levels -------------------------------------------------------- */

bool map3d_range_kept(const Map3DRange *r, int level)
{
    if (!r) return false;
    if (level <= 0) return true;
    if (r->part == MAP3D_PART_GROUND || r->part == MAP3D_PART_ROAD) return true;
    if (level >= 2) return false;
    /* Level 1: markings and the small buildings go. */
    if (r->part == MAP3D_PART_MARK) return false;
    if (r->part == MAP3D_PART_BUILDING) return r->detail != MAP3D_DETAIL_NEAR;
    return true;
}

uint32_t map3d_kept_vertices(const Map3DMesh *m, int level)
{
    if (!m) return 0;
    uint32_t n = 0;
    for (uint32_t i = 0; i < m->range_count; i++)
        if (map3d_range_kept(&m->ranges[i], level)) n += m->ranges[i].count;
    return n;
}
