/* Fast C99 0.10mm-Grid 2-Layer PathFinder A* Engine for kb60_revA PCB Router.
 * Compile: gcc -O3 -shared -o tools/astar_core.dll tools/astar_core.c -lm
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

typedef struct {
    float f;
    float g;
    int32_t u;
} HeapNode;

typedef struct {
    int32_t nx, ny, nxy;
    /* Static / fixed grids (size 2*nxy unless noted) */
    uint8_t *static_narrow;   /* tracks w <= 0.22 mm */
    uint8_t *static_wide;     /* tracks w >  0.22 mm */
    uint8_t *fixed_blk;
    int32_t *fixed_own;
    int32_t *pad_own;         /* B.Cu + In1.Cu pad clearance owner (size 2*nxy) */

    /* Via static / fixed grids (size nxy) */
    uint8_t *via_static;
    int32_t *fixed_via_own;
    int32_t *pad_via_own;

    /* Dynamic PathFinder occupancy grids */
    uint16_t *occ_cnt;        /* size 2*nxy: track+via keepout halo count */
    int32_t  *occ_sum;        /* size 2*nxy: sum of net IDs */
    uint16_t *via_cnt;        /* size nxy:   actual via-to-via halo count */
    int32_t  *via_sum;        /* size nxy:   sum of net IDs */
    float    *hist;           /* size 2*nxy: PathFinder track history cost */
    float    *via_hist;       /* size nxy:   PathFinder via history cost */

    /* Reusable A* scratch buffers */
    uint32_t *visit_stamp;
    uint32_t *goal_stamp;
    float    *g_val;
    int32_t  *parent;
    uint32_t  cur_stamp;
    uint32_t  cur_goal_stamp;

    HeapNode *heap;
    int32_t   heap_cap;
} RouterCtx;

API RouterCtx *router_create(
    int32_t nx, int32_t ny,
    uint8_t *static_narrow, uint8_t *static_wide,
    uint8_t *fixed_blk, int32_t *fixed_own, int32_t *pad_own,
    uint8_t *via_static, int32_t *fixed_via_own, int32_t *pad_via_own,
    uint16_t *occ_cnt, int32_t *occ_sum,
    uint16_t *via_cnt, int32_t *via_sum, float *hist, float *via_hist
) {
    RouterCtx *ctx = (RouterCtx *)calloc(1, sizeof(RouterCtx));
    ctx->nx = nx;
    ctx->ny = ny;
    ctx->nxy = nx * ny;
    ctx->static_narrow = static_narrow;
    ctx->static_wide = static_wide;
    ctx->fixed_blk = fixed_blk;
    ctx->fixed_own = fixed_own;
    ctx->pad_own = pad_own;
    ctx->via_static = via_static;
    ctx->fixed_via_own = fixed_via_own;
    ctx->pad_via_own = pad_via_own;
    ctx->occ_cnt = occ_cnt;
    ctx->occ_sum = occ_sum;
    ctx->via_cnt = via_cnt;
    ctx->via_sum = via_sum;
    ctx->hist = hist;
    ctx->via_hist = via_hist;

    int32_t n2 = 2 * ctx->nxy;
    ctx->visit_stamp = (uint32_t *)calloc(n2, sizeof(uint32_t));
    ctx->goal_stamp  = (uint32_t *)calloc(n2, sizeof(uint32_t));
    ctx->g_val       = (float *)malloc(n2 * sizeof(float));
    ctx->parent      = (int32_t *)malloc(n2 * sizeof(int32_t));
    ctx->heap_cap    = 1500000;
    ctx->heap        = (HeapNode *)malloc(ctx->heap_cap * sizeof(HeapNode));
    return ctx;
}

API void router_destroy(RouterCtx *ctx) {
    if (!ctx) return;
    free(ctx->visit_stamp);
    free(ctx->goal_stamp);
    free(ctx->g_val);
    free(ctx->parent);
    free(ctx->heap);
    free(ctx);
}

static inline void heap_push(RouterCtx *ctx, int32_t *hsize, float f, float g, int32_t u) {
    int32_t i = (*hsize)++;
    if (i >= ctx->heap_cap) {
        ctx->heap_cap *= 2;
        ctx->heap = (HeapNode *)realloc(ctx->heap, ctx->heap_cap * sizeof(HeapNode));
    }
    HeapNode *h = ctx->heap;
    while (i > 0) {
        int32_t p = (i - 1) >> 1;
        if (h[p].f <= f) break;
        h[i] = h[p];
        i = p;
    }
    h[i].f = f;
    h[i].g = g;
    h[i].u = u;
}

static inline HeapNode heap_pop(RouterCtx *ctx, int32_t *hsize) {
    HeapNode *h = ctx->heap;
    HeapNode top = h[0];
    int32_t n = --(*hsize);
    if (n > 0) {
        HeapNode last = h[n];
        int32_t i = 0;
        while (1) {
            int32_t l = (i << 1) + 1;
            if (l >= n) break;
            int32_t r = l + 1;
            int32_t m = (r < n && h[r].f < h[l].f) ? r : l;
            if (last.f <= h[m].f) break;
            h[i] = h[m];
            i = m;
        }
        h[i] = last;
    }
    return top;
}

/* Check track legality & congestion cost at cell nu=(lyr,nx,ny).
 * For wide/high-clr tracks (extra_r > 0), checks cardinal +/-extra_r & diagonals.
 * Near start/goal (skip_static_extra=1), skips fixed/pad checks at +/-extra_r so wide
 * tracks can cleanly exit fine-pitch necked pad escapes.
 * Returns -1.0f if strictly forbidden, else extra penalty >= 0.0f.
 */
static inline float eval_track_cell(
    const RouterCtx *ctx, int32_t lyr, int32_t ix, int32_t iy,
    int32_t nid, int32_t extra_r, int32_t skip_static_extra, float p_fac, const uint8_t *stat_blk
) {
    int32_t ny = ctx->ny;
    int32_t nx = ctx->nx;
    int32_t off = lyr * ctx->nxy;
    int32_t u = off + ix * ny + iy;

    if (stat_blk[u]) return -1.0f;
    if (ctx->fixed_blk[u] && ctx->fixed_own[u] != nid) return -1.0f;
    int32_t po = ctx->pad_own[u];
    if (po != 0 && po != nid) return -1.0f;

    float pen = 0.0f;
    uint16_t c = ctx->occ_cnt[u];
    if (c > 0 && ctx->occ_sum[u] != (int32_t)c * nid) {
        if (p_fac <= 0.0f) return -1.0f;
        pen += (1.0f + ctx->hist[u]) * (p_fac * (float)c);
    }

    if (extra_r > 0) {
        int32_t d = (extra_r >= 3) ? 2 : 1;
        int32_t dxs[8] = {extra_r, -extra_r, 0, 0,  d, -d,  d, -d};
        int32_t dys[8] = {0, 0, extra_r, -extra_r,  d,  d, -d, -d};
        float max_ep = 0.0f;
        for (int k = 0; k < 8; k++) {
            int32_t cx = ix + dxs[k], cy = iy + dys[k];
            if (cx < 0 || cx >= nx || cy < 0 || cy >= ny) return -1.0f;
            int32_t cu = off + cx * ny + cy;
            if (ctx->fixed_blk[cu] && ctx->fixed_own[cu] != nid) return -1.0f;
            if (!skip_static_extra) {
                int32_t cpo = ctx->pad_own[cu];
                if (cpo != 0 && cpo != nid) return -1.0f;
            }
            uint16_t cc = ctx->occ_cnt[cu];
            if (cc > 0 && ctx->occ_sum[cu] != (int32_t)cc * nid) {
                if (p_fac <= 0.0f) return -1.0f;
                float ep = 0.90f * (1.0f + ctx->hist[cu]) * (p_fac * (float)cc);
                if (ep > max_ep) max_ep = ep;
            }
        }
        pen += max_ep;
    }
    return pen;
}

static inline float eval_via_cell(
    const RouterCtx *ctx, int32_t ix, int32_t iy, int32_t nid, int32_t extra_r, float p_fac
) {
    int32_t ny = ctx->ny;
    int32_t nx = ctx->nx;
    int32_t base = ix * ny + iy;
    if (ctx->via_static[base]) return -1.0f;
    int32_t fvo = ctx->fixed_via_own[base];
    if (fvo != 0 && fvo != nid) return -1.0f;
    int32_t pvo = ctx->pad_via_own[base];
    if (pvo != 0 && pvo != nid) return -1.0f;

    float vpen = 0.0f;
    uint16_t vc = ctx->via_cnt[base];
    if (vc > 0 && ctx->via_sum[base] != (int32_t)vc * nid) {
        if (p_fac <= 0.0f) return -1.0f;
        vpen += (1.0f + ctx->via_hist[base]) * (2.8f * p_fac * (float)vc);
    }

    /* High-clearance nets (extra_r >= 1: PWR/SPI/0.20mm) check +/-4 cardinal & +/-3 diag
     * so via-to-0.15mm-track clearance is >= 0.275mm (strictly > 0.20mm)! */
    int32_t rc = (extra_r >= 1) ? 4 : 3;
    int32_t rd = (extra_r >= 1) ? 3 : 2;
    int32_t ox[9] = {0, rc, -rc, 0, 0,  rd, -rd,  rd, -rd};
    int32_t oy[9] = {0, 0, 0, rc, -rc,  rd,  rd, -rd, -rd};
    float max_op = 0.0f;
    for (int lyr = 0; lyr < 2; lyr++) {
        int32_t off = lyr * ctx->nxy;
        for (int k = 0; k < 9; k++) {
            int32_t cx = ix + ox[k], cy = iy + oy[k];
            if (cx < 0 || cx >= nx || cy < 0 || cy >= ny) return -1.0f;
            int32_t cu = off + cx * ny + cy;
            uint16_t oc = ctx->occ_cnt[cu];
            if (oc > 0 && ctx->occ_sum[cu] != (int32_t)oc * nid) {
                if (p_fac <= 0.0f) return -1.0f;
                float op = 1.6f * (1.0f + ctx->hist[cu]) * (p_fac * (float)oc);
                if (op > max_op) max_op = op;
            }
        }
    }
    return vpen + max_op;
}

/* Run multi-source multi-target 4-connected HV Manhattan A* from any node in starts[0..n_starts-1]
 * to any node in targets[0..n_targets-1].
 * Writes path into out_path[0..max_out-1] (in start->goal order) and returns path length (0 on fail).
 */
API int32_t astar_search(
    RouterCtx *ctx,
    const int32_t *starts, int32_t n_starts,
    const int32_t *targets, int32_t n_targets,
    int32_t nid,
    int32_t is_wide,
    int32_t extra_r,
    float p_fac,
    float hw,
    int32_t max_expansions,
    int32_t *out_path, int32_t max_out
) {
    if (n_starts <= 0 || n_targets <= 0) return 0;
    int32_t nx = ctx->nx, ny = ctx->ny, nxy = ctx->nxy;
    const uint8_t *stat_blk = is_wide ? ctx->static_wide : ctx->static_narrow;

    ctx->cur_goal_stamp++;
    uint32_t gst = ctx->cur_goal_stamp;

    int32_t sbase0 = (starts[0] >= nxy) ? (starts[0] - nxy) : starts[0];
    int32_t sx0 = sbase0 / ny, sy0 = sbase0 - sx0 * ny;

    int32_t tx = sx0, ty = sy0, best_td = 1000000000;
    for (int32_t i = 0; i < n_targets; i++) {
        int32_t tu = targets[i];
        ctx->goal_stamp[tu] = gst;
        int32_t tb = (tu >= nxy) ? (tu - nxy) : tu;
        int32_t ux = tb / ny, uy = tb - ux * ny;
        int32_t td = abs(ux - sx0) + abs(uy - sy0);
        if (td < best_td) { best_td = td; tx = ux; ty = uy; }
    }

    ctx->cur_stamp++;
    uint32_t st = ctx->cur_stamp;
    uint32_t *vst = ctx->visit_stamp;
    uint32_t *gstm = ctx->goal_stamp;
    float *gval = ctx->g_val;
    int32_t *par = ctx->parent;

    int32_t hsize = 0;
    for (int32_t i = 0; i < n_starts; i++) {
        int32_t su = starts[i];
        if (gstm[su] == gst) {
            out_path[0] = su;
            return 1;
        }
        if (vst[su] == st) continue;
        vst[su] = st;
        gval[su] = 0.0f;
        par[su] = -1;
        int32_t sb = (su >= nxy) ? (su - nxy) : su;
        int32_t sx = sb / ny, sy = sb - sx * ny;
        float h0 = (float)(abs(tx - sx) + abs(ty - sy)) * hw;
        heap_push(ctx, &hsize, h0, 0.0f, su);
    }

    const int32_t ddx[4] = {0, 0, 1, -1};
    const int32_t ddy[4] = {1, -1, 0, 0};
    const int32_t du[4]  = {1, -1, ny, -ny};
    /* B.Cu prefers vertical (Y), In1.Cu prefers horizontal (X) */
    const float sc_bcu[4] = {1.00f, 1.00f, 1.12f, 1.12f};
    const float sc_in1[4] = {1.12f, 1.12f, 1.00f, 1.00f};

    int32_t expansions = 0;
    while (hsize > 0) {
        HeapNode cur = heap_pop(ctx, &hsize);
        int32_t u = cur.u;
        if (gstm[u] == gst) {
            /* Reconstruct path */
            int32_t len = 0;
            int32_t p = u;
            while (p != -1 && len < max_out) {
                out_path[len++] = p;
                p = par[p];
            }
            for (int32_t i = 0; i < len / 2; i++) {
                int32_t tmp = out_path[i];
                out_path[i] = out_path[len - 1 - i];
                out_path[len - 1 - i] = tmp;
            }
            return len;
        }
        if (cur.g > gval[u] + 1e-3f) continue;
        if (++expansions > max_expansions) return 0;

        int32_t lyr, base, ou;
        const float *sc;
        if (u >= nxy) { lyr = 1; base = u - nxy; ou = base; sc = sc_in1; }
        else          { lyr = 0; base = u;       ou = base + nxy; sc = sc_bcu; }
        int32_t ix = base / ny;
        int32_t iy = base - ix * ny;
        int32_t near_start = (cur.g <= 6.5f) ? 1 : 0;

        for (int k = 0; k < 4; k++) {
            int32_t nxi = ix + ddx[k], nyi = iy + ddy[k];
            if (nxi < 0 || nxi >= nx || nyi < 0 || nyi >= ny) continue;
            int32_t nu = u + du[k];
            float pen = 0.0f;
            if (gstm[nu] != gst) {
                pen = eval_track_cell(ctx, lyr, nxi, nyi, nid, extra_r, near_start, p_fac, stat_blk);
                if (pen < 0.0f) continue;
            }
            float ng = cur.g + sc[k] + pen;
            if (vst[nu] != st || ng < gval[nu]) {
                vst[nu] = st;
                gval[nu] = ng;
                par[nu] = u;
                float h = (float)(abs(tx - nxi) + abs(ty - nyi)) * hw;
                heap_push(ctx, &hsize, ng + h, ng, nu);
            }
        }

        /* Via transition (cost 18.0 = 1.8mm detour, prevents unnecessary via spam!) */
        float vpen = eval_via_cell(ctx, ix, iy, nid, extra_r, p_fac);
        if (vpen >= 0.0f) {
            int32_t olyr = 1 - lyr;
            float open = 0.0f;
            if (gstm[ou] != gst) {
                open = eval_track_cell(ctx, olyr, ix, iy, nid, extra_r, near_start, p_fac, stat_blk);
            }
            if (open >= 0.0f) {
                float ng = cur.g + 22.0f + vpen + open;
                if (vst[ou] != st || ng < gval[ou]) {
                    vst[ou] = st;
                    gval[ou] = ng;
                    par[ou] = u;
                    float h = (float)(abs(tx - ix) + abs(ty - iy)) * hw;
                    heap_push(ctx, &hsize, ng + h, ng, ou);
                }
            }
        }
    }
    return 0;
}

/* Fast C segment/via disk stamper into unique cell list (returns count written to out_cells). */
API int32_t seg_cells_c(
    int32_t nx, int32_t ny, float grid,
    float x1, float y1, float x2, float y2, float radius,
    int32_t lyr_offset, int32_t *out_cells, int32_t max_out
) {
    float xmin = (x1 < x2 ? x1 : x2) - radius;
    float xmax = (x1 > x2 ? x1 : x2) + radius;
    float ymin = (y1 < y2 ? y1 : y2) - radius;
    float ymax = (y1 > y2 ? y1 : y2) + radius;
    int32_t ix0 = (int32_t)ceilf(xmin / grid); if (ix0 < 0) ix0 = 0;
    int32_t ix1 = (int32_t)floorf(xmax / grid); if (ix1 >= nx) ix1 = nx - 1;
    int32_t iy0 = (int32_t)ceilf(ymin / grid); if (iy0 < 0) iy0 = 0;
    int32_t iy1 = (int32_t)floorf(ymax / grid); if (iy1 >= ny) iy1 = ny - 1;
    if (ix0 > ix1 || iy0 > iy1) return 0;

    float dx = x2 - x1, dy = y2 - y1;
    float l2 = dx * dx + dy * dy;
    float r2 = radius * radius;
    int32_t cnt = 0;

    for (int32_t ix = ix0; ix <= ix1; ix++) {
        float x = ix * grid;
        int32_t row = lyr_offset + ix * ny;
        for (int32_t iy = iy0; iy <= iy1; iy++) {
            float y = iy * grid;
            float d2;
            if (l2 < 1e-12f) {
                float ex = x - x1, ey = y - y1;
                d2 = ex * ex + ey * ey;
            } else {
                float t = ((x - x1) * dx + (y - y1) * dy) / l2;
                if (t < 0.0f) t = 0.0f; else if (t > 1.0f) t = 1.0f;
                float ex = x - (x1 + t * dx), ey = y - (y1 + t * dy);
                d2 = ex * ex + ey * ey;
            }
            if (d2 <= r2) {
                if (cnt < max_out) out_cells[cnt++] = row + iy;
            }
        }
    }
    return cnt;
}

/* Batch update occupancy arrays in C (delta = +1 or -1) */
API void batch_stamp_u16_i32(
    uint16_t *cnt, int32_t *sum,
    const int32_t *cells, int32_t n, int32_t nid, int32_t delta
) {
    if (delta > 0) {
        for (int32_t i = 0; i < n; i++) {
            int32_t u = cells[i];
            cnt[u]++;
            sum[u] += nid;
        }
    } else {
        for (int32_t i = 0; i < n; i++) {
            int32_t u = cells[i];
            cnt[u]--;
            sum[u] -= nid;
        }
    }
}
