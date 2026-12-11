/*
 * ESP32-CAM Detection Server (ภาษา C, Windows)
 * ดึงสตรีม MJPEG จาก ESP32-CAM -> ถอดรหัส -> ตรวจสิ่งแปลกปลอมบนพื้นเรียบ -> ส่งสตรีมที่ประมวลผลแล้วให้หน้าเว็บ
 *
 * Endpoint:
 *   /stream?ip=IP&view=result|overlay|mask|gray
 *   /api/status?ip=IP
 *   /api/set?ip=IP&flat=8&tol=25&margin=10&thr=0&area=100
 *
 * Build: ดู build.bat   Run: detect_server.exe [port] [public_dir]
 */
#define _WIN32_WINNT 0x0600
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <process.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <ctype.h>
#include <time.h>

#ifdef _MSC_VER
#pragma comment(lib, "ws2_32.lib")
#endif

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#include "stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#define MAXOBJ 16
#define MAX_IGN 8
#define MAXWORKERS 8
#define IDLE_MS 15000   /* ใช้เมื่อปิด keep_alive เท่านั้น */
#define CONFIG_FILE "server_config.jsonl"

enum { LINE_IDLE = 0, LINE_MOVING = 1, LINE_SETTLING = 2, LINE_OK = 3, LINE_NG = 4 };

/* ======================================================================
 *  ตัวตรวจจับ (พอร์ตจาก Python/OpenCV + โซนตรวจ/ยกเว้น + สี + ความนิ่ง)
 * ====================================================================== */
typedef struct { int x0, y0, x1, y1; } NormBox; /* พิกัด 0..1000 */
typedef struct {
    int flat, tol, margin, thr, area, hull, gap;
    int min_roi_pct, motion_thr, confirm_frames, chroma;
    NormBox roi_box;
    int n_ign;
    NormBox ign[MAX_IGN];
} Params;
typedef struct { int x, y, w, h; } Box;
typedef struct {
    int n; Box box[MAXOBJ];
    float roi_pct, thr, motion; int has_roi, dom;
} Result;

typedef struct {
    int W, H, cap;
    uint8_t *gray, *gb, *flatm, *cand, *tmpb, *roi, *vis, *g2, *dif, *dmask, *zmask, *prev_gb;
    uint8_t *r2, *g2c, *b2;
    uint32_t *I1, *I2, *IR, *IG, *IB, *stk;
    int has_prev;
} Det;

static void det_free(Det *d) {
    free(d->gray); free(d->gb); free(d->flatm); free(d->cand); free(d->tmpb);
    free(d->roi); free(d->vis); free(d->g2); free(d->dif); free(d->dmask);
    free(d->zmask); free(d->prev_gb); free(d->r2); free(d->g2c); free(d->b2);
    free(d->I1); free(d->I2); free(d->IR); free(d->IG); free(d->IB); free(d->stk);
    memset(d, 0, sizeof(*d));
}

static int det_alloc(Det *d, int W, int H) {
    if (d->W == W && d->H == H && d->gray) return 1;
    det_free(d);
    int N = W * H;
    d->W = W; d->H = H; d->cap = N;
    d->gray = malloc(N); d->gb = malloc(N); d->flatm = malloc(N); d->cand = malloc(N);
    d->tmpb = malloc(N); d->roi = malloc(N); d->vis = malloc(N); d->g2 = malloc(N);
    d->dif = malloc(N); d->dmask = malloc(N); d->zmask = malloc(N); d->prev_gb = malloc(N);
    d->r2 = malloc(N); d->g2c = malloc(N); d->b2 = malloc(N);
    size_t isz = (size_t)(W + 1) * (H + 1) * 4;
    d->I1 = malloc(isz); d->I2 = malloc(isz);
    d->IR = malloc(isz); d->IG = malloc(isz); d->IB = malloc(isz);
    d->stk = malloc((size_t)N * 4);
    return d->gray && d->gb && d->flatm && d->cand && d->tmpb && d->roi && d->vis &&
           d->g2 && d->dif && d->dmask && d->zmask && d->prev_gb &&
           d->r2 && d->g2c && d->b2 &&
           d->I1 && d->I2 && d->IR && d->IG && d->IB && d->stk;
}

static void integral_img(const Det *d, const uint8_t *s, uint32_t *I, int sq) {
    int W = d->W, H = d->H, S = W + 1;
    for (int x = 0; x <= W; x++) I[x] = 0;
    for (int y = 0; y < H; y++) {
        uint32_t row = 0;
        I[(y + 1) * S] = 0;
        for (int x = 0; x < W; x++) {
            uint32_t v = s[y * W + x];
            if (sq) v *= v;
            row += v;
            I[(y + 1) * S + x + 1] = I[y * S + x + 1] + row;
        }
    }
}

/* ผลรวมในหน้าต่าง (2r+1)^2 (unsigned wraparound ทำให้ถูกต้อง) */
static uint32_t boxsum(const Det *d, const uint32_t *I, int x, int y, int r, int *area) {
    int W = d->W, H = d->H, S = W + 1;
    int x0 = x - r < 0 ? 0 : x - r, x1 = x + r + 1 > W ? W : x + r + 1;
    int y0 = y - r < 0 ? 0 : y - r, y1 = y + r + 1 > H ? H : y + r + 1;
    *area = (x1 - x0) * (y1 - y0);
    return I[y1 * S + x1] - I[y0 * S + x1] - I[y1 * S + x0] + I[y0 * S + x0];
}

/* erode/dilate สี่เหลี่ยมรัศมี r (ภาพ 0/1) แบบ O(W*H) */
static void morph(Det *d, uint8_t *a, int r, int erode) {
    int W = d->W, H = d->H;
    if (r <= 0) return;
    uint8_t tgt = erode ? 0 : 1;
    int rx = r < W ? r : W - 1;
    for (int y = 0; y < H; y++) {
        const uint8_t *row = a + y * W;
        uint8_t *dst = d->tmpb + y * W;
        int cnt = 0;
        for (int xx = 0; xx <= rx; xx++) if (row[xx] == tgt) cnt++;
        for (int x = 0; x < W; x++) {
            dst[x] = erode ? (cnt == 0) : (cnt > 0);
            int add = x + r + 1, rem = x - r;
            if (add < W && row[add] == tgt) cnt++;
            if (rem >= 0 && row[rem] == tgt) cnt--;
        }
    }
    int *col = (int *)d->stk;
    memset(col, 0, (size_t)W * sizeof(int));
    int ry = r < H ? r : H - 1;
    for (int yy = 0; yy <= ry; yy++) {
        const uint8_t *src = d->tmpb + yy * W;
        for (int x = 0; x < W; x++) if (src[x] == tgt) col[x]++;
    }
    for (int y = 0; y < H; y++) {
        uint8_t *dst = a + y * W;
        for (int x = 0; x < W; x++) dst[x] = erode ? (col[x] == 0) : (col[x] > 0);
        int add = y + r + 1, rem = y - r;
        if (add < H) {
            const uint8_t *sadd = d->tmpb + add * W;
            for (int x = 0; x < W; x++) if (sadd[x] == tgt) col[x]++;
        }
        if (rem >= 0) {
            const uint8_t *srem = d->tmpb + rem * W;
            for (int x = 0; x < W; x++) if (srem[x] == tgt) col[x]--;
        }
    }
}

typedef struct { int n, x0, y0, x1, y1; } Blob;

static Blob flood(Det *d, const uint8_t *src, uint8_t match, uint8_t *out, int seed) {
    int W = d->W, H = d->H;
    Blob b = {0, W, H, -1, -1};
    uint32_t *stk = d->stk;
    int sp = 0, j;
    stk[sp++] = seed; out[seed] = 1;
    while (sp) {
        int i = (int)stk[--sp];
        int x = i % W, y = i / W;
        b.n++;
        if (x < b.x0) b.x0 = x;
        if (x > b.x1) b.x1 = x;
        if (y < b.y0) b.y0 = y;
        if (y > b.y1) b.y1 = y;
        if (x > 0)     { j = i - 1; if (!out[j] && src[j] == match) { out[j] = 1; stk[sp++] = j; } }
        if (x < W - 1) { j = i + 1; if (!out[j] && src[j] == match) { out[j] = 1; stk[sp++] = j; } }
        if (y > 0)     { j = i - W; if (!out[j] && src[j] == match) { out[j] = 1; stk[sp++] = j; } }
        if (y < H - 1) { j = i + W; if (!out[j] && src[j] == match) { out[j] = 1; stk[sp++] = j; } }
    }
    return b;
}

typedef struct { int x, y; } Pt;

static int cmp_pt(const void *a, const void *b) {
    const Pt *p = (const Pt *)a, *q = (const Pt *)b;
    return (p->x != q->x) ? (p->x - q->x) : (p->y - q->y);
}

static long long cross_pt(Pt o, Pt a, Pt b) {
    return (long long)(a.x - o.x) * (b.y - o.y) - (long long)(a.y - o.y) * (b.x - o.x);
}

/* ปิดรอยแหว่งขอบ ROI ด้วย 2D Convex Hull (Andrew's Monotone Chain) + scanline fill */
static void fill_convex_hull(Det *d) {
    int W = d->W, H = d->H;
    Pt *pts = malloc((size_t)(2 * H) * sizeof(Pt));
    Pt *hull = malloc((size_t)(2 * H + 2) * sizeof(Pt));
    int *lx = malloc((size_t)H * sizeof(int));
    int *rx = malloc((size_t)H * sizeof(int));
    if (!pts || !hull || !lx || !rx) { free(pts); free(hull); free(lx); free(rx); return; }

    int np = 0;
    for (int y = 0; y < H; y++) {
        const uint8_t *row = d->roi + y * W;
        int x0 = -1, x1 = -1;
        for (int x = 0; x < W; x++) if (row[x]) { x0 = x; break; }
        if (x0 < 0) continue;
        for (int x = W - 1; x >= x0; x--) if (row[x]) { x1 = x; break; }
        pts[np++] = (Pt){x0, y};
        if (x1 != x0) pts[np++] = (Pt){x1, y};
    }
    if (np >= 3) {
        qsort(pts, (size_t)np, sizeof(Pt), cmp_pt);
        int k = 0;
        for (int i = 0; i < np; i++) {
            while (k >= 2 && cross_pt(hull[k - 2], hull[k - 1], pts[i]) <= 0) k--;
            hull[k++] = pts[i];
        }
        for (int i = np - 2, t = k + 1; i >= 0; i--) {
            while (k >= t && cross_pt(hull[k - 2], hull[k - 1], pts[i]) <= 0) k--;
            hull[k++] = pts[i];
        }
        int m = k - 1;
        if (m >= 3) {
            for (int y = 0; y < H; y++) { lx[y] = W; rx[y] = -1; }
            for (int i = 0; i < m; i++) {
                int j = (i + 1) % m;
                int x1 = hull[i].x, y1 = hull[i].y, x2 = hull[j].x, y2 = hull[j].y;
                if (y1 == y2) {
                    int lo = x1 < x2 ? x1 : x2, hi = x1 > x2 ? x1 : x2;
                    if (lo < lx[y1]) lx[y1] = lo;
                    if (hi > rx[y1]) rx[y1] = hi;
                } else {
                    int ylo = y1 < y2 ? y1 : y2, yhi = y1 > y2 ? y1 : y2;
                    for (int y = ylo; y <= yhi; y++) {
                        int xi = (int)floorf(x1 + (float)(y - y1) * (x2 - x1) / (float)(y2 - y1) + 0.5f);
                        if (xi < 0) xi = 0;
                        if (xi >= W) xi = W - 1;
                        if (xi < lx[y]) lx[y] = xi;
                        if (xi > rx[y]) rx[y] = xi;
                    }
                }
            }
            for (int y = 0; y < H; y++)
                if (lx[y] <= rx[y]) memset(d->roi + y * W + lx[y], 1, (size_t)(rx[y] - lx[y] + 1));
        }
    }
    free(pts); free(hull); free(lx); free(rx);
}

static void norm_to_px(const NormBox *nb, int W, int H, int *x0, int *y0, int *x1, int *y1) {
    int a = (nb->x0 < nb->x1) ? nb->x0 : nb->x1;
    int b = (nb->x0 < nb->x1) ? nb->x1 : nb->x0;
    int c = (nb->y0 < nb->y1) ? nb->y0 : nb->y1;
    int d = (nb->y0 < nb->y1) ? nb->y1 : nb->y0;
    *x0 = (a * W) / 1000; if (*x0 < 0) *x0 = 0; if (*x0 > W) *x0 = W;
    *x1 = (b * W) / 1000; if (*x1 < 0) *x1 = 0; if (*x1 > W) *x1 = W;
    *y0 = (c * H) / 1000; if (*y0 < 0) *y0 = 0; if (*y0 > H) *y0 = H;
    *y1 = (d * H) / 1000; if (*y1 < 0) *y1 = 0; if (*y1 > H) *y1 = H;
}

static void det_run(Det *d, const uint8_t *rgb, int W, int H, const Params *p, Result *R) {
    memset(R, 0, sizeof(*R));
    R->dom = -1;
    if (!det_alloc(d, W, H)) return;
    int N = W * H, area;
    memset(d->roi, 0, N);
    memset(d->dmask, 0, N);

    /* 0) Zone mask: Inspection ROI + Ignore Zones */
    int rx0 = 0, ry0 = 0, rx1 = W, ry1 = H;
    if (p->roi_box.x1 > p->roi_box.x0 && p->roi_box.y1 > p->roi_box.y0) {
        norm_to_px(&p->roi_box, W, H, &rx0, &ry0, &rx1, &ry1);
        if (rx1 - rx0 < 16 || ry1 - ry0 < 16) { rx0 = 0; ry0 = 0; rx1 = W; ry1 = H; }
    }
    memset(d->zmask, 0, N);
    for (int y = ry0; y < ry1; y++)
        memset(d->zmask + y * W + rx0, 1, (size_t)(rx1 - rx0));
    for (int k = 0; k < p->n_ign && k < MAX_IGN; k++) {
        int ix0, iy0, ix1, iy1;
        norm_to_px(&p->ign[k], W, H, &ix0, &iy0, &ix1, &iy1);
        if (ix1 > ix0 && iy1 > iy0) {
            for (int y = iy0; y < iy1; y++)
                memset(d->zmask + y * W + ix0, 0, (size_t)(ix1 - ix0));
        }
    }
    int zoneArea = 0;
    for (int i = 0; i < N; i++) zoneArea += d->zmask[i];
    if (zoneArea < 200) return;

    for (int i = 0; i < N; i++)
        d->gray[i] = (uint8_t)((rgb[3 * i] * 299 + rgb[3 * i + 1] * 587 + rgb[3 * i + 2] * 114) / 1000);

    /* 1) blur 5x5 + integral + motion */
    integral_img(d, d->gray, d->I1, 0);
    integral_img(d, d->gray, d->I2, 1);
    long long msum = 0;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int i = y * W + x;
            uint32_t s = boxsum(d, d->I1, x, y, 2, &area);
            uint8_t g = (uint8_t)(s / area);
            d->gb[i] = g;
            if (d->has_prev && d->zmask[i]) {
                int md = (int)g - (int)d->prev_gb[i];
                msum += (md < 0 ? -md : md);
            }
        }
    if (d->has_prev) R->motion = (float)msum / (float)zoneArea;
    memcpy(d->prev_gb, d->gb, (size_t)N);
    d->has_prev = 1;

    /* 2) พื้นที่เรียบ: local std 9x9 < flat (เฉพาะใน zone) */
    float lim = (float)p->flat * p->flat;
    int flatCount = 0;
    uint32_t hist[256] = {0};
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int i = y * W + x;
            if (!d->zmask[i]) { d->flatm[i] = 0; continue; }
            int a;
            uint32_t s1 = boxsum(d, d->I1, x, y, 4, &a);
            uint32_t s2 = boxsum(d, d->I2, x, y, 4, &a);
            float m = (float)s1 / a;
            float var = (float)s2 / a - m * m;
            uint8_t f = var < lim;
            d->flatm[i] = f;
            if (f) { hist[d->gb[i]]++; flatCount++; }
        }
    if (flatCount < 200) return;

    /* 3) สีพื้น = ยอด histogram (smooth 7 ช่อง) */
    int dom = 0; uint32_t best = 0;
    for (int i = 0; i < 256; i++) {
        uint32_t s = 0;
        for (int k = -3; k <= 3; k++) { int j = i + k; if (j >= 0 && j < 256) s += hist[j]; }
        if (s > best) { best = s; dom = i; }
    }
    R->dom = dom;

    /* 4) candidate + open/close */
    for (int i = 0; i < N; i++) {
        int df = (int)d->gb[i] - dom; if (df < 0) df = -df;
        d->cand[i] = (d->zmask[i] && d->flatm[i] && df <= p->tol) ? 1 : 0;
    }
    morph(d, d->cand, 2, 1); morph(d, d->cand, 2, 0);
    morph(d, d->cand, 2, 0); morph(d, d->cand, 2, 1);

    /* 5) ก้อนใหญ่สุด -> ROI, ถมรู */
    memset(d->vis, 0, N);
    int bestN = 0, bestSeed = -1;
    for (int i = 0; i < N; i++)
        if (d->cand[i] == 1 && !d->vis[i]) {
            Blob b = flood(d, d->cand, 1, d->vis, i);
            if (b.n > bestN) { bestN = b.n; bestSeed = i; }
        }
    if (bestSeed < 0) return;
    flood(d, d->cand, 1, d->roi, bestSeed);

    memset(d->vis, 0, N);
    for (int x = 0; x < W; x++) {
        if (!d->roi[x] && !d->vis[x]) flood(d, d->roi, 0, d->vis, x);
        int j = (H - 1) * W + x;
        if (!d->roi[j] && !d->vis[j]) flood(d, d->roi, 0, d->vis, j);
    }
    for (int y = 0; y < H; y++) {
        int j = y * W;
        if (!d->roi[j] && !d->vis[j]) flood(d, d->roi, 0, d->vis, j);
        j = y * W + W - 1;
        if (!d->roi[j] && !d->vis[j]) flood(d, d->roi, 0, d->vis, j);
    }
    for (int i = 0; i < N; i++) if (!d->roi[i] && !d->vis[i]) d->roi[i] = 1;

    if (p->hull) fill_convex_hull(d);
    morph(d, d->roi, p->margin, 1);
    for (int i = 0; i < N; i++) if (!d->zmask[i]) d->roi[i] = 0;

    int roiCnt = 0, candCnt = 0;
    long long sumR = 0, sumG = 0, sumB = 0;
    for (int i = 0; i < N; i++) {
        if (d->roi[i]) {
            roiCnt++;
            if (d->cand[i]) {
                candCnt++;
                sumR += rgb[3 * i];
                sumG += rgb[3 * i + 1];
                sumB += rgb[3 * i + 2];
            }
        }
    }
    if (roiCnt == 0) return;
    if (candCnt == 0) {
        for (int i = 0; i < N; i++) if (d->roi[i]) { sumR += rgb[3 * i]; sumG += rgb[3 * i + 1]; sumB += rgb[3 * i + 2]; }
        candCnt = roiCnt;
    }
    R->has_roi = 1;
    R->roi_pct = 100.0f * roiCnt / zoneArea;
    if (R->roi_pct > 100.0f) R->roi_pct = 100.0f;

    uint8_t domR = (uint8_t)(sumR / candCnt);
    uint8_t domG = (uint8_t)(sumG / candCnt);
    uint8_t domB = (uint8_t)(sumB / candCnt);

    /* 6) พื้นหลังประมาณจากค่าเฉลี่ยหน้าต่างใหญ่ (เฉพาะพิกเซลพื้นหลัง ไม่ให้วัตถุมืด/สว่างดึงค่าพื้นหลังเพี้ยน) */
    int use_chroma = p->chroma > 0;
    for (int i = 0; i < N; i++) {
        int bg_px = (d->roi[i] && d->cand[i]);
        d->g2[i] = bg_px ? d->gb[i] : (uint8_t)dom;
        if (use_chroma) {
            d->r2[i]  = bg_px ? rgb[3 * i]     : domR;
            d->g2c[i] = bg_px ? rgb[3 * i + 1] : domG;
            d->b2[i]  = bg_px ? rgb[3 * i + 2] : domB;
        }
    }
    integral_img(d, d->g2, d->I1, 0);
    if (use_chroma) {
        integral_img(d, d->r2, d->IR, 0);
        integral_img(d, d->g2c, d->IG, 0);
        integral_img(d, d->b2, d->IB, 0);
    }
    int ks = (H < W ? H : W) / 4;
    if (ks < 31) ks = 31;
    int rr = ks / 2;
    uint32_t h1[256] = {0}, h2[256] = {0};
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int i = y * W + x;
            if (!d->roi[i]) { d->dif[i] = 0; continue; }
            uint32_t s = boxsum(d, d->I1, x, y, rr, &area);
            int bg = (int)(s / area);
            int gdf = (int)d->gb[i] - bg; if (gdf < 0) gdf = -gdf;
            int df = gdf;
            if (use_chroma) {
                int bgr = (int)(boxsum(d, d->IR, x, y, rr, &area) / area);
                int bgg = (int)(boxsum(d, d->IG, x, y, rr, &area) / area);
                int bgb = (int)(boxsum(d, d->IB, x, y, rr, &area) / area);
                int dr = (int)rgb[3 * i] - bgr;
                int dg = (int)rgb[3 * i + 1] - bgg;
                int db = (int)rgb[3 * i + 2] - bgb;
                int dl = (dr * 299 + dg * 587 + db * 114) / 1000;
                int cr = dr - dl; if (cr < 0) cr = -cr;
                int cg = dg - dl; if (cg < 0) cg = -cg;
                int cb = db - dl; if (cb < 0) cb = -cb;
                int cmax = cr > cg ? cr : cg; if (cb > cmax) cmax = cb;
                int cdf = (cmax * p->chroma) / 50;
                if (cdf > df) df = cdf;
                if (df > 255) df = 255;
            }
            d->dif[i] = (uint8_t)df;
            h1[df]++;
        }

    /* 7) threshold: median + 6*1.4826*MAD */
    float thr;
    if (p->thr <= 0) {
        int med = 0; uint32_t c = 0, half = (roiCnt + 1) / 2;
        for (int v = 0; v < 256; v++) { c += h1[v]; if (c >= half) { med = v; break; } }
        for (int v = 0; v < 256; v++) { int a = v - med; if (a < 0) a = -a; h2[a] += h1[v]; }
        int mad = 0; c = 0;
        for (int v = 0; v < 256; v++) { c += h2[v]; if (c >= half) { mad = v; break; } }
        thr = med + 6 * 1.4826f * mad;
        if (thr < 15) thr = 15;
    } else thr = (float)p->thr;
    R->thr = thr;

    for (int i = 0; i < N; i++) d->dmask[i] = (d->roi[i] && d->zmask[i] && d->dif[i] > thr) ? 1 : 0;
    morph(d, d->dmask, 2, 1); morph(d, d->dmask, 2, 0);
    if (p->gap > 0) {
        int cr = p->gap > 30 ? 30 : p->gap;
        morph(d, d->dmask, cr, 0); morph(d, d->dmask, cr, 1);
    }
    for (int i = 0; i < N; i++) if (!d->roi[i] || !d->zmask[i]) d->dmask[i] = 0;

    /* 8) รวมเป็นวัตถุ + เชื่อมกล่องที่อยู่ใกล้กัน (สำหรับวัตถุมีลวดลาย) */
    Box raw[64]; int rn = 0;
    memset(d->vis, 0, N);
    for (int i = 0; i < N && rn < 64; i++)
        if (d->dmask[i] && !d->vis[i]) {
            Blob b = flood(d, d->dmask, 1, d->vis, i);
            if (b.n >= p->area) {
                raw[rn++] = (Box){b.x0, b.y0, b.x1 - b.x0 + 1, b.y1 - b.y0 + 1};
            }
        }
    if (p->gap > 0 && rn > 1) {
        int mgap = p->gap * 2;
        int merged = 1;
        while (merged) {
            merged = 0;
            for (int i = 0; i < rn && !merged; i++) {
                for (int j = i + 1; j < rn; j++) {
                    Box a = raw[i], b = raw[j];
                    int ax1 = a.x + a.w, ay1 = a.y + a.h;
                    int bx1 = b.x + b.w, by1 = b.y + b.h;
                    if (a.x <= bx1 + mgap && b.x <= ax1 + mgap &&
                        a.y <= by1 + mgap && b.y <= ay1 + mgap) {
                        int nx0 = a.x < b.x ? a.x : b.x;
                        int ny0 = a.y < b.y ? a.y : b.y;
                        int nx1 = ax1 > bx1 ? ax1 : bx1;
                        int ny1 = ay1 > by1 ? ay1 : by1;
                        raw[i] = (Box){nx0, ny0, nx1 - nx0, ny1 - ny0};
                        raw[j] = raw[--rn];
                        merged = 1;
                        break;
                    }
                }
            }
        }
    }
    for (int i = 0; i < rn && R->n < MAXOBJ; i++) R->box[R->n++] = raw[i];
}

/* ---------------- วาดผลลง RGB ---------------- */
static void put(uint8_t *rgb, int W, int H, int x, int y, int r, int g, int b) {
    if (x < 0 || y < 0 || x >= W || y >= H) return;
    uint8_t *q = rgb + 3 * (y * W + x);
    q[0] = (uint8_t)r; q[1] = (uint8_t)g; q[2] = (uint8_t)b;
}

static void draw_dashed_rect(uint8_t *rgb, int W, int H, int x0, int y0, int x1, int y1, int r, int g, int b) {
    if (x1 <= x0 || y1 <= y0) return;
    for (int x = x0; x < x1; x++) if (((x / 5) & 1) == 0) { put(rgb, W, H, x, y0, r, g, b); put(rgb, W, H, x, y1 - 1, r, g, b); }
    for (int y = y0; y < y1; y++) if (((y / 5) & 1) == 0) { put(rgb, W, H, x0, y, r, g, b); put(rgb, W, H, x1 - 1, y, r, g, b); }
}

static void draw_zones(uint8_t *rgb, int W, int H, const Params *p, int tint_ign) {
    if (p->roi_box.x1 > p->roi_box.x0 && p->roi_box.y1 > p->roi_box.y0) {
        int x0, y0, x1, y1;
        norm_to_px(&p->roi_box, W, H, &x0, &y0, &x1, &y1);
        draw_dashed_rect(rgb, W, H, x0, y0, x1, y1, 250, 204, 21);
    }
    for (int k = 0; k < p->n_ign && k < MAX_IGN; k++) {
        int x0, y0, x1, y1;
        norm_to_px(&p->ign[k], W, H, &x0, &y0, &x1, &y1);
        if (tint_ign) {
            for (int y = y0; y < y1; y++)
                for (int x = x0; x < x1; x++) {
                    uint8_t *q = rgb + 3 * (y * W + x);
                    q[0] = (uint8_t)(q[0] * 0.5 + 80);
                    q[1] = (uint8_t)(q[1] * 0.4);
                    q[2] = (uint8_t)(q[2] * 0.4);
                }
        }
        draw_dashed_rect(rgb, W, H, x0, y0, x1, y1, 249, 115, 22);
    }
}

static void draw_boxes(uint8_t *rgb, int W, int H, const Result *R) {
    for (int k = 0; k < R->n; k++) {
        const Box *b = &R->box[k];
        for (int t = 0; t < 2; t++) {
            int x0 = b->x - t, y0 = b->y - t, x1 = b->x + b->w - 1 + t, y1 = b->y + b->h - 1 + t;
            for (int x = x0; x <= x1; x++) { put(rgb, W, H, x, y0, 255, 0, 0); put(rgb, W, H, x, y1, 255, 0, 0); }
            for (int y = y0; y <= y1; y++) { put(rgb, W, H, x0, y, 255, 0, 0); put(rgb, W, H, x1, y, 255, 0, 0); }
        }
    }
}

static void draw_roi_edge(const Det *d, uint8_t *rgb) {
    int W = d->W, H = d->H;
    for (int y = 1; y < H - 1; y++)
        for (int x = 1; x < W - 1; x++) {
            int i = y * W + x;
            if (d->roi[i] && (!d->roi[i - 1] || !d->roi[i + 1] || !d->roi[i - W] || !d->roi[i + W]))
                put(rgb, W, H, x, y, 0, 220, 0);
        }
}

/* ======================================================================
 *  Worker: ต่อกล้อง 1 ตัว (thread อ่านภาพ + thread ประมวลผล)
 * ====================================================================== */
enum { V_RESULT, V_OVERLAY, V_MASK, V_GRAY, V_COUNT };
static const char *VIEW_NAMES[V_COUNT] = {"result", "overlay", "mask", "gray"};

typedef struct Worker {
    char ip[64];
    char name[96];
    volatile int running, online;
    Params p;
    int auto_save, cooldown, keep_alive, save_raw;
    int prev_objects;
    int cap_latched;
    int line_state;      /* LINE_IDLE..LINE_NG */
    int ng_streak, ok_streak, unit_status;
    int ok_count, ng_count;
    ULONGLONG last_cap_ms, clear_since_ms, absent_since_ms;
    int cap_count;
    char last_cap_ts[40];
    CRITICAL_SECTION cs;
    CONDITION_VARIABLE cv_frame, cv_out;
    uint8_t *jin; size_t jin_len, jin_cap; unsigned fseq;
    uint8_t *out[V_COUNT]; size_t outlen[V_COUNT], outcap[V_COUNT]; unsigned pseq;
    uint8_t *out_raw; size_t out_raw_len, out_raw_cap;
    volatile int viewers[V_COUNT];
    Result res; float fps;
    volatile ULONGLONG last_access;
    HANDLE hr, hp;
} Worker;

static Worker *workers[MAXWORKERS];
static CRITICAL_SECTION wtab;

typedef struct { uint8_t *d; size_t n, cap; } MemBuf;
static void wcb(void *ctx, void *data, int size) {
    MemBuf *m = (MemBuf *)ctx;
    if (m->n + size > m->cap) {
        m->cap = (m->n + size) * 2;
        if (m->cap < 256) m->cap = 256;
        m->d = realloc(m->d, m->cap);
    }
    memcpy(m->d + m->n, data, size);
    m->n += size;
}

static void mb_printf(MemBuf *m, const char *fmt, ...) {
    va_list ap, ap2;
    va_start(ap, fmt);
    va_copy(ap2, ap);
    int need = vsnprintf(NULL, 0, fmt, ap);
    va_end(ap);
    if (need > 0) {
        if (m->n + (size_t)need + 1 > m->cap) {
            m->cap = (m->n + (size_t)need + 1) * 2;
            if (m->cap < 512) m->cap = 512;
            m->d = realloc(m->d, m->cap);
        }
        vsnprintf((char *)m->d + m->n, (size_t)need + 1, fmt, ap2);
        m->n += (size_t)need;
    }
    va_end(ap2);
}

static void mb_json_str(MemBuf *m, const char *s) {
    wcb(m, "\"", 1);
    if (s) {
        for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
            unsigned char c = *p;
            if (c == '"' || c == '\\') { char e[2] = {'\\', (char)c}; wcb(m, e, 2); }
            else if (c == '\n') wcb(m, "\\n", 2);
            else if (c == '\r') wcb(m, "\\r", 2);
            else if (c == '\t') wcb(m, "\\t", 2);
            else if (c < 0x20) { char e[7]; snprintf(e, sizeof(e), "\\u%04x", c); wcb(m, e, 6); }
            else wcb(m, &c, 1);
        }
    }
    wcb(m, "\"", 1);
}

/* ======================================================================
 *  Capture History (บันทึกภาพเมื่อตรวจพบสิ่งแปลกปลอม พร้อมชื่อเครื่อง/IP)
 * ====================================================================== */
#define CAPTURES_DIR "captures"
#define HISTORY_FILE "captures/history.jsonl"

typedef struct {
    char id[128];
    char file[144];
    char raw_file[148];
    char ip[64];
    char name[96];
    char ts[40];
    long long epoch;
    int objects;
    float roi_pct, thr;
    int manual;
    int nbox;
    Box box[MAXOBJ];
} CapRec;

static CapRec *cap_recs = NULL;
static size_t cap_cnt = 0, cap_cap = 0;
static unsigned cap_seq = 0;
static CRITICAL_SECTION cap_cs;

static void cap_push_mem(const CapRec *r) {
    if (cap_cnt == cap_cap) {
        cap_cap = cap_cap ? cap_cap * 2 : 128;
        cap_recs = realloc(cap_recs, cap_cap * sizeof(CapRec));
    }
    cap_recs[cap_cnt++] = *r;
}

static void cap_to_json(MemBuf *m, const CapRec *r) {
    mb_printf(m, "{\"id\":"); mb_json_str(m, r->id);
    mb_printf(m, ",\"file\":"); mb_json_str(m, r->file);
    if (r->raw_file[0]) { mb_printf(m, ",\"raw_file\":"); mb_json_str(m, r->raw_file); }
    mb_printf(m, ",\"ip\":"); mb_json_str(m, r->ip);
    mb_printf(m, ",\"name\":"); mb_json_str(m, r->name[0] ? r->name : r->ip);
    mb_printf(m, ",\"ts\":"); mb_json_str(m, r->ts);
    mb_printf(m, ",\"epoch\":%lld,\"objects\":%d,\"roi_pct\":%.1f,", r->epoch, r->objects, r->roi_pct);
    if (r->thr > 0.0f) mb_printf(m, "\"thr\":%.1f,", r->thr);
    else mb_printf(m, "\"thr\":null,");
    mb_printf(m, "\"manual\":%s,\"boxes\":[", r->manual ? "true" : "false");
    for (int k = 0; k < r->nbox; k++)
        mb_printf(m, "%s[%d,%d,%d,%d]", k ? "," : "", r->box[k].x, r->box[k].y, r->box[k].w, r->box[k].h);
    mb_printf(m, "]}");
}

static int jget_str(const char *line, const char *key, char *out, size_t outn) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char *p = strstr(line, pat);
    if (!p) return 0;
    p += strlen(pat);
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < outn) {
        if (*p == '\\' && p[1]) {
            p++;
            if (*p == 'n') out[i++] = '\n';
            else if (*p == 'r') out[i++] = '\r';
            else if (*p == 't') out[i++] = '\t';
            else out[i++] = *p;
            p++;
        } else {
            out[i++] = *p++;
        }
    }
    out[i] = 0;
    return 1;
}

static int jget_num(const char *line, const char *key, double *out) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(line, pat);
    if (!p) return 0;
    p += strlen(pat);
    if (strncmp(p, "null", 4) == 0) return 0;
    if (strncmp(p, "true", 4) == 0) { *out = 1; return 1; }
    if (strncmp(p, "false", 5) == 0) { *out = 0; return 1; }
    *out = atof(p);
    return 1;
}

static void jget_boxes(const char *line, CapRec *r) {
    r->nbox = 0;
    const char *p = strstr(line, "\"boxes\":[");
    if (!p) return;
    p += 9;
    while (*p && *p != ']' && r->nbox < MAXOBJ) {
        if (*p == '[') {
            int x = 0, y = 0, w = 0, h = 0;
            if (sscanf(p, "[%d,%d,%d,%d]", &x, &y, &w, &h) == 4) {
                r->box[r->nbox++] = (Box){x, y, w, h};
            }
            const char *q = strchr(p, ']');
            if (!q) break;
            p = q + 1;
        } else p++;
    }
}

static void captures_init(void) {
    InitializeCriticalSection(&cap_cs);
    CreateDirectoryA(CAPTURES_DIR, NULL);
    FILE *f = fopen(HISTORY_FILE, "rb");
    if (!f) return;
    char line[4096];
    while (fgets(line, sizeof(line), f)) {
        CapRec r; memset(&r, 0, sizeof(r));
        if (!jget_str(line, "id", r.id, sizeof(r.id))) continue;
        if (!jget_str(line, "file", r.file, sizeof(r.file))) continue;
        char fp[260]; snprintf(fp, sizeof(fp), "%s/%s", CAPTURES_DIR, r.file);
        if (GetFileAttributesA(fp) == INVALID_FILE_ATTRIBUTES) continue;
        jget_str(line, "raw_file", r.raw_file, sizeof(r.raw_file));
        jget_str(line, "ip", r.ip, sizeof(r.ip));
        jget_str(line, "name", r.name, sizeof(r.name));
        jget_str(line, "ts", r.ts, sizeof(r.ts));
        double dv = 0;
        if (jget_num(line, "epoch", &dv)) r.epoch = (long long)dv;
        if (jget_num(line, "objects", &dv)) r.objects = (int)dv;
        if (jget_num(line, "roi_pct", &dv)) r.roi_pct = (float)dv;
        if (jget_num(line, "thr", &dv)) r.thr = (float)dv;
        if (jget_num(line, "manual", &dv)) r.manual = (int)dv;
        jget_boxes(line, &r);
        cap_push_mem(&r);
    }
    fclose(f);
}

static int captures_count_for_ip(const char *ip, char *last_ts, size_t lts_n) {
    int cnt = 0;
    if (last_ts && lts_n) last_ts[0] = 0;
    EnterCriticalSection(&cap_cs);
    for (size_t i = 0; i < cap_cnt; i++) {
        if (strcmp(cap_recs[i].ip, ip) == 0) {
            cnt++;
            if (last_ts && lts_n) {
                strncpy(last_ts, cap_recs[i].ts, lts_n - 1);
                last_ts[lts_n - 1] = 0;
            }
        }
    }
    LeaveCriticalSection(&cap_cs);
    return cnt;
}

static int save_capture(const char *ip, const char *name, const uint8_t *jpg, size_t jpg_len,
                        const uint8_t *raw_jpg, size_t raw_len,
                        const Result *R, int manual, CapRec *out_rec) {
    if (!jpg || jpg_len == 0) return 0;
    SYSTEMTIME st; GetLocalTime(&st);
    char safe_ip[64]; size_t j = 0;
    for (size_t i = 0; ip[i] && j + 1 < sizeof(safe_ip); i++)
        safe_ip[j++] = (ip[i] == '.' || ip[i] == ':') ? '_' : ip[i];
    safe_ip[j] = 0;

    CapRec r; memset(&r, 0, sizeof(r));
    snprintf(r.ip, sizeof(r.ip), "%s", ip);
    snprintf(r.name, sizeof(r.name), "%s", (name && name[0]) ? name : ip);
    snprintf(r.ts, sizeof(r.ts), "%04u-%02u-%02u %02u:%02u:%02u",
             (unsigned)st.wYear, (unsigned)st.wMonth, (unsigned)st.wDay,
             (unsigned)st.wHour, (unsigned)st.wMinute, (unsigned)st.wSecond);
    r.epoch = (long long)time(NULL);
    r.objects = R ? R->n : 0;
    r.roi_pct = R ? R->roi_pct : 0.0f;
    r.thr = (R && R->has_roi) ? R->thr : 0.0f;
    r.manual = manual ? 1 : 0;
    if (R) {
        r.nbox = R->n < MAXOBJ ? R->n : MAXOBJ;
        for (int k = 0; k < r.nbox; k++) r.box[k] = R->box[k];
    }

    EnterCriticalSection(&cap_cs);
    unsigned seq = ++cap_seq;
    snprintf(r.id, sizeof(r.id), "%04u%02u%02u_%02u%02u%02u_%03u_%s_%u",
             (unsigned)(st.wYear % 10000), (unsigned)(st.wMonth % 100), (unsigned)(st.wDay % 100),
             (unsigned)(st.wHour % 100), (unsigned)(st.wMinute % 100), (unsigned)(st.wSecond % 100),
             (unsigned)(st.wMilliseconds % 1000), safe_ip, seq);
    snprintf(r.file, sizeof(r.file), "%.136s.jpg", r.id);
    if (raw_jpg && raw_len > 0) snprintf(r.raw_file, sizeof(r.raw_file), "%.136s_raw.jpg", r.id);
    LeaveCriticalSection(&cap_cs);

    char fp[280];
    snprintf(fp, sizeof(fp), "%s/%s", CAPTURES_DIR, r.file);
    FILE *imgf = fopen(fp, "wb");
    if (!imgf) return 0;
    size_t wr = fwrite(jpg, 1, jpg_len, imgf);
    fclose(imgf);
    if (wr != jpg_len) { DeleteFileA(fp); return 0; }

    if (r.raw_file[0] && raw_jpg && raw_len > 0) {
        char rfp[280];
        snprintf(rfp, sizeof(rfp), "%s/%s", CAPTURES_DIR, r.raw_file);
        FILE *rf = fopen(rfp, "wb");
        if (rf) {
            size_t rwr = fwrite(raw_jpg, 1, raw_len, rf);
            fclose(rf);
            if (rwr != raw_len) { DeleteFileA(rfp); r.raw_file[0] = 0; }
        } else {
            r.raw_file[0] = 0;
        }
    }

    MemBuf line = {0};
    cap_to_json(&line, &r);
    wcb(&line, "\n", 1);

    EnterCriticalSection(&cap_cs);
    cap_push_mem(&r);
    FILE *hf = fopen(HISTORY_FILE, "ab");
    if (hf) { fwrite(line.d, 1, line.n, hf); fclose(hf); }
    LeaveCriticalSection(&cap_cs);

    free(line.d);
    if (out_rec) *out_rec = r;
    return 1;
}

static int delete_captures(const char *id, const char *ip_filter, int del_all, size_t *remaining) {
    int deleted = 0;
    EnterCriticalSection(&cap_cs);
    size_t keep = 0;
    for (size_t i = 0; i < cap_cnt; i++) {
        int match = del_all ||
                    (id && id[0] && strcmp(cap_recs[i].id, id) == 0) ||
                    (ip_filter && ip_filter[0] && strcmp(cap_recs[i].ip, ip_filter) == 0);
        if (match) {
            char fp[280];
            snprintf(fp, sizeof(fp), "%s/%s", CAPTURES_DIR, cap_recs[i].file);
            DeleteFileA(fp);
            if (cap_recs[i].raw_file[0]) {
                snprintf(fp, sizeof(fp), "%s/%s", CAPTURES_DIR, cap_recs[i].raw_file);
                DeleteFileA(fp);
            }
            deleted++;
        } else {
            if (keep != i) cap_recs[keep] = cap_recs[i];
            keep++;
        }
    }
    cap_cnt = keep;
    FILE *hf = fopen(HISTORY_FILE, "wb");
    if (hf) {
        MemBuf buf = {0};
        for (size_t i = 0; i < cap_cnt; i++) {
            buf.n = 0;
            cap_to_json(&buf, &cap_recs[i]);
            wcb(&buf, "\n", 1);
            fwrite(buf.d, 1, buf.n, hf);
        }
        free(buf.d);
        fclose(hf);
    }
    if (remaining) *remaining = cap_cnt;
    LeaveCriticalSection(&cap_cs);
    return deleted;
}

static SOCKET connect_cam(const char *ip) {
    char host[64]; int port = 80;
    strncpy(host, ip, sizeof(host) - 1); host[sizeof(host) - 1] = 0;
    char *c = strchr(host, ':');
    if (c) { *c = 0; port = atoi(c + 1); }
    char ps[12]; snprintf(ps, sizeof(ps), "%d", port);
    struct addrinfo hints, *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET; hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host, ps, &hints, &res) != 0 || !res) return INVALID_SOCKET;
    SOCKET s = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (s == INVALID_SOCKET) { freeaddrinfo(res); return s; }
    DWORD to = 3000;
    int nodelay = 1;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (const char *)&to, sizeof(to));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, (const char *)&to, sizeof(to));
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&nodelay, sizeof(nodelay));
    if (connect(s, res->ai_addr, (int)res->ai_addrlen) != 0) {
        closesocket(s); freeaddrinfo(res); return INVALID_SOCKET;
    }
    freeaddrinfo(res);
    return s;
}

static uint8_t *find_bytes(uint8_t *h, size_t hn, const char *n, size_t nn) {
    if (hn < nn) return NULL;
    for (size_t i = 0; i + nn <= hn; i++)
        if (h[i] == (uint8_t)n[0] && memcmp(h + i, n, nn) == 0) return h + i;
    return NULL;
}

static void publish_frame(Worker *w, const uint8_t *data, size_t n) {
    EnterCriticalSection(&w->cs);
    if (n > w->jin_cap) { w->jin_cap = n * 2; w->jin = realloc(w->jin, w->jin_cap); }
    memcpy(w->jin, data, n);
    w->jin_len = n;
    w->fseq++;
    LeaveCriticalSection(&w->cs);
    WakeConditionVariable(&w->cv_frame);
}

static unsigned __stdcall reader_thread(void *arg) {
    Worker *w = (Worker *)arg;
    size_t cap = 1 << 20;
    uint8_t *buf = malloc(cap);
    while (w->running) {
        SOCKET s = connect_cam(w->ip);
        if (s == INVALID_SOCKET) { w->online = 0; Sleep(2000); continue; }
        char req[160];
        int rl = snprintf(req, sizeof(req), "GET / HTTP/1.1\r\nHost: %s\r\nConnection: keep-alive\r\n\r\n", w->ip);
        send(s, req, rl, 0);
        size_t len = 0;
        int timeouts = 0;
        while (w->running) {
            if (len + 8192 > cap) {
                if (cap > (16u << 20)) { len = 0; }           /* ป้องกันบวมไม่จำกัด */
                else { cap *= 2; buf = realloc(buf, cap); }
            }
            int n = recv(s, (char *)buf + len, (int)(cap - len), 0);
            if (n > 0) { len += n; timeouts = 0; }
            else if (n < 0 && WSAGetLastError() == WSAETIMEDOUT && ++timeouts < 3) continue;
            else break;

            for (;;) {
                uint8_t *cl = find_bytes(buf, len, "Content-Length:", 15);
                if (!cl) { if (len > 4096) { memmove(buf, buf + len - 64, 64); len = 64; } break; }
                size_t off = (size_t)(cl - buf);
                long flen = atol((char *)cl + 15);
                uint8_t *he = find_bytes(cl, len - off, "\r\n\r\n", 4);
                if (!he) break;
                size_t start = (size_t)(he - buf) + 4;
                /* ข้ามขอบ chunk (ถ้ามี) จนถึง FF D8 */
                size_t q = start;
                while (q + 1 < len && q < start + 32 && !(buf[q] == 0xFF && buf[q + 1] == 0xD8)) q++;
                if (q + 1 >= len || !(buf[q] == 0xFF && buf[q + 1] == 0xD8)) {
                    if (len < start + 40) break;               /* ข้อมูลยังมาไม่ครบ */
                    memmove(buf, buf + start, len - start); len -= start; continue;
                }
                if (flen <= 0 || flen > (8 << 20)) { memmove(buf, buf + q, len - q); len -= q; continue; }
                if (len < q + (size_t)flen) break;             /* รอภาพให้ครบ */
                publish_frame(w, buf + q, (size_t)flen);
                w->online = 1;
                size_t used = q + (size_t)flen;
                memmove(buf, buf + used, len - used); len -= used;
            }
        }
        closesocket(s);
        w->online = 0;
        Sleep(500);
    }
    free(buf);
    return 0;
}

static void ensure_out(Worker *w, int v, size_t n) {
    if (n > w->outcap[v]) { w->outcap[v] = n * 2; w->out[v] = realloc(w->out[v], w->outcap[v]); }
}

static unsigned __stdcall processor_thread(void *arg) {
    Worker *w = (Worker *)arg;
    Det det; memset(&det, 0, sizeof(det));
    uint8_t *local = NULL; size_t lcap = 0;
    unsigned last = 0, frames = 0;
    float fps = 0;
    ULONGLONG win_start = GetTickCount64();

    while (w->running) {
        if (!w->keep_alive && GetTickCount64() - w->last_access > IDLE_MS) { w->running = 0; break; }
        EnterCriticalSection(&w->cs);
        while (w->fseq == last && w->running)
            if (!SleepConditionVariableCS(&w->cv_frame, &w->cs, 200)) break;
        if (w->fseq == last) { LeaveCriticalSection(&w->cs); continue; }
        last = w->fseq;
        size_t n = w->jin_len;
        if (n > lcap) { lcap = n * 2; local = realloc(local, lcap); }
        memcpy(local, w->jin, n);
        Params p = w->p;
        LeaveCriticalSection(&w->cs);

        int W, H, c;
        uint8_t *rgb = stbi_load_from_memory(local, (int)n, &W, &H, &c, 3);
        if (!rgb) continue;

        Result R;
        det_run(&det, rgb, W, H, &p, &R);

        ULONGLONG now = GetTickCount64();
        int do_cap = 0, save_raw_flag = 1;
        char dev_name[96];
        EnterCriticalSection(&w->cs);
        snprintf(dev_name, sizeof(dev_name), "%s", w->name);
        save_raw_flag = w->save_raw;

        int present = R.has_roi && (p.min_roi_pct <= 0 || R.roi_pct >= (float)p.min_roi_pct);
        int moving = (p.motion_thr > 0 && det.has_prev && R.motion > (float)p.motion_thr);
        int req = p.confirm_frames < 1 ? 1 : p.confirm_frames;

        if (!present) {
            w->ng_streak = 0;
            w->ok_streak = 0;
            w->line_state = LINE_IDLE;
            if (w->absent_since_ms == 0) w->absent_since_ms = now;
            else if (now - w->absent_since_ms >= 1000ULL) {
                w->cap_latched = 0;
                w->unit_status = 0;
            }
        } else if (moving) {
            w->absent_since_ms = 0;
            w->ng_streak = 0;
            w->ok_streak = 0;
            if (w->line_state != LINE_NG || !w->cap_latched)
                w->line_state = LINE_MOVING;
        } else {
            w->absent_since_ms = 0;
            if (R.n > 0) {
                w->ng_streak++;
                w->ok_streak = 0;
                w->clear_since_ms = 0;
                if (w->ng_streak >= req) {
                    w->line_state = LINE_NG;
                    if (w->unit_status != 2) {
                        if (w->unit_status == 1 && w->ok_count > 0) w->ok_count--;
                        w->ng_count++;
                        w->unit_status = 2;
                    }
                    if (w->auto_save && !w->cap_latched) {
                        if (w->last_cap_ms == 0 || (now - w->last_cap_ms) >= (ULONGLONG)w->cooldown * 1000ULL) {
                            do_cap = 1;
                            w->cap_latched = 1;
                            w->last_cap_ms = now;
                        }
                    }
                } else {
                    if (w->unit_status != 2) w->line_state = LINE_SETTLING;
                }
            } else {
                w->ok_streak++;
                w->ng_streak = 0;
                if (w->clear_since_ms == 0) w->clear_since_ms = now;
                else if (now - w->clear_since_ms >= 1500ULL) w->cap_latched = 0;

                if (w->ok_streak >= req) {
                    if (w->unit_status == 0) {
                        w->ok_count++;
                        w->unit_status = 1;
                    }
                    w->line_state = LINE_OK;
                } else if (w->line_state != LINE_OK && w->line_state != LINE_NG) {
                    w->line_state = LINE_SETTLING;
                }
            }
        }
        w->prev_objects = R.n;
        LeaveCriticalSection(&w->cs);

        int need[V_COUNT], any_viewer = 0;
        for (int v = 0; v < V_COUNT; v++) {
            need[v] = w->viewers[v] > 0;
            if (need[v]) any_viewer = 1;
        }
        if (any_viewer || do_cap) need[V_RESULT] = 1;
        int jq = do_cap ? 92 : 80;

        MemBuf mb[V_COUNT]; memset(mb, 0, sizeof(mb));
        int N = W * H;
        for (int v = 0; v < V_COUNT; v++) {
            if (!need[v]) continue;
            if (v == V_RESULT || v == V_OVERLAY) {
                uint8_t *img = malloc((size_t)N * 3);
                memcpy(img, rgb, (size_t)N * 3);
                if (R.has_roi) {
                    if (v == V_OVERLAY)
                        for (int i = 0; i < N; i++)
                            if (det.roi[i]) {
                                img[3 * i]     = (uint8_t)(img[3 * i] * 0.6);
                                img[3 * i + 1] = (uint8_t)(img[3 * i + 1] * 0.6 + 80);
                                img[3 * i + 2] = (uint8_t)(img[3 * i + 2] * 0.6);
                            }
                    draw_roi_edge(&det, img);
                }
                draw_zones(img, W, H, &p, v == V_OVERLAY);
                if (v == V_RESULT) draw_boxes(img, W, H, &R);
                stbi_write_jpg_to_func(wcb, &mb[v], W, H, 3, img, (v == V_RESULT) ? jq : 80);
                free(img);
            } else if (v == V_MASK) {
                uint8_t *img = malloc(N);
                for (int i = 0; i < N; i++) img[i] = det.dmask[i] ? 255 : 0;
                stbi_write_jpg_to_func(wcb, &mb[v], W, H, 1, img, 80);
                free(img);
            } else {
                stbi_write_jpg_to_func(wcb, &mb[v], W, H, 1, det.gray, 80);
            }
        }
        stbi_image_free(rgb);

        frames++;
        ULONGLONG dt = now - win_start;
        if (dt >= 1000) {
            float cur = (float)frames * 1000.0f / (float)dt;
            fps = (fps <= 0.0f) ? cur : (0.6f * fps + 0.4f * cur);
            frames = 0;
            win_start = now;
        } else if (fps <= 0.0f && dt >= 250) {
            fps = (float)frames * 1000.0f / (float)dt;
        }

        EnterCriticalSection(&w->cs);
        for (int v = 0; v < V_COUNT; v++) {
            if (!need[v]) continue;
            ensure_out(w, v, mb[v].n);
            memcpy(w->out[v], mb[v].d, mb[v].n);
            w->outlen[v] = mb[v].n;
        }
        if (n > w->out_raw_cap) { w->out_raw_cap = n * 2; w->out_raw = realloc(w->out_raw, w->out_raw_cap); }
        if (w->out_raw) { memcpy(w->out_raw, local, n); w->out_raw_len = n; }
        w->res = R; w->fps = fps;
        w->pseq++;
        LeaveCriticalSection(&w->cs);
        WakeAllConditionVariable(&w->cv_out);
        if (do_cap && mb[V_RESULT].n > 0) {
            CapRec rec;
            if (save_capture(w->ip, dev_name, mb[V_RESULT].d, mb[V_RESULT].n,
                             save_raw_flag ? local : NULL, save_raw_flag ? n : 0, &R, 0, &rec)) {
                EnterCriticalSection(&w->cs);
                w->cap_count++;
                snprintf(w->last_cap_ts, sizeof(w->last_cap_ts), "%s", rec.ts);
                LeaveCriticalSection(&w->cs);
            } else {
                EnterCriticalSection(&w->cs);
                w->cap_latched = 0;
                LeaveCriticalSection(&w->cs);
            }
        }
        for (int v = 0; v < V_COUNT; v++) free(mb[v].d);
    }
    free(local);
    det_free(&det);
    return 0;
}

static void worker_start(Worker *w) {
    w->running = 1;
    w->online = 0;
    w->last_access = GetTickCount64();
    w->hr = (HANDLE)_beginthreadex(NULL, 0, reader_thread, w, 0, NULL);
    w->hp = (HANDLE)_beginthreadex(NULL, 0, processor_thread, w, 0, NULL);
}

static void init_default_worker(Worker *w, const char *ip) {
    strncpy(w->ip, ip, sizeof(w->ip) - 1);
    w->p.flat = 8; w->p.tol = 100; w->p.margin = 0; w->p.thr = 0; w->p.area = 100; w->p.hull = 1; w->p.gap = 6;
    w->p.min_roi_pct = 20; w->p.motion_thr = 8; w->p.confirm_frames = 3; w->p.chroma = 50;
    w->auto_save = 1; w->cooldown = 5; w->keep_alive = 1; w->save_raw = 1;
    w->cap_count = captures_count_for_ip(ip, w->last_cap_ts, sizeof(w->last_cap_ts));
    InitializeCriticalSection(&w->cs);
    InitializeConditionVariable(&w->cv_frame);
    InitializeConditionVariable(&w->cv_out);
}

static void worker_config_json(MemBuf *m, const Worker *w) {
    mb_printf(m, "{\"ip\":"); mb_json_str(m, w->ip);
    mb_printf(m, ",\"name\":"); mb_json_str(m, w->name[0] ? w->name : w->ip);
    mb_printf(m, ",\"flat\":%d,\"tol\":%d,\"margin\":%d,\"thr\":%d,\"area\":%d,\"hull\":%d,\"gap\":%d",
              w->p.flat, w->p.tol, w->p.margin, w->p.thr, w->p.area, w->p.hull, w->p.gap);
    mb_printf(m, ",\"min_roi_pct\":%d,\"motion_thr\":%d,\"confirm_frames\":%d,\"chroma\":%d",
              w->p.min_roi_pct, w->p.motion_thr, w->p.confirm_frames, w->p.chroma);
    mb_printf(m, ",\"auto_save\":%d,\"cooldown\":%d,\"keep_alive\":%d,\"save_raw\":%d",
              w->auto_save, w->cooldown, w->keep_alive, w->save_raw);
    mb_printf(m, ",\"roi_box\":[%d,%d,%d,%d],\"ign\":[",
              w->p.roi_box.x0, w->p.roi_box.y0, w->p.roi_box.x1, w->p.roi_box.y1);
    for (int k = 0; k < w->p.n_ign && k < MAX_IGN; k++)
        mb_printf(m, "%s[%d,%d,%d,%d]", k ? "," : "",
                  w->p.ign[k].x0, w->p.ign[k].y0, w->p.ign[k].x1, w->p.ign[k].y1);
    mb_printf(m, "]}");
}

static void config_save(void) {
    MemBuf m = {0};
    EnterCriticalSection(&wtab);
    for (int i = 0; i < MAXWORKERS; i++) {
        Worker *w = workers[i];
        if (!w) continue;
        EnterCriticalSection(&w->cs);
        worker_config_json(&m, w);
        LeaveCriticalSection(&w->cs);
        wcb(&m, "\n", 1);
    }
    LeaveCriticalSection(&wtab);
    FILE *f = fopen(CONFIG_FILE, "wb");
    if (f) {
        if (m.n > 0) fwrite(m.d, 1, m.n, f);
        fclose(f);
    }
    free(m.d);
}

static void jget_normbox(const char *line, const char *key, NormBox *b) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":[", key);
    const char *p = strstr(line, pat);
    if (!p) return;
    p += strlen(pat);
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    if (sscanf(p, "%d,%d,%d,%d", &x0, &y0, &x1, &y1) == 4) {
        b->x0 = x0; b->y0 = y0; b->x1 = x1; b->y1 = y1;
    }
}

static void jget_ignboxes(const char *line, Params *pr) {
    pr->n_ign = 0;
    const char *p = strstr(line, "\"ign\":[");
    if (!p) return;
    p += 7;
    while (*p && *p != ']' && pr->n_ign < MAX_IGN) {
        if (*p == '[') {
            int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
            if (sscanf(p, "[%d,%d,%d,%d]", &x0, &y0, &x1, &y1) == 4) {
                pr->ign[pr->n_ign++] = (NormBox){x0, y0, x1, y1};
            }
            const char *q = strchr(p, ']');
            if (!q) break;
            p = q + 1;
        } else p++;
    }
}

static void config_init(void) {
    FILE *f = fopen(CONFIG_FILE, "rb");
    if (!f) return;
    char line[4096];
    while (fgets(line, sizeof(line), f)) {
        char ip[64] = "";
        if (!jget_str(line, "ip", ip, sizeof(ip)) || !ip[0]) continue;
        Worker *w = calloc(1, sizeof(Worker));
        if (!w) continue;
        init_default_worker(w, ip);
        jget_str(line, "name", w->name, sizeof(w->name));
        double dv = 0;
        if (jget_num(line, "flat", &dv)) w->p.flat = (int)dv;
        if (jget_num(line, "tol", &dv)) w->p.tol = (int)dv;
        if (jget_num(line, "margin", &dv)) w->p.margin = (int)dv;
        if (jget_num(line, "thr", &dv)) w->p.thr = (int)dv;
        if (jget_num(line, "area", &dv)) w->p.area = (int)dv;
        if (jget_num(line, "hull", &dv)) w->p.hull = ((int)dv) ? 1 : 0;
        if (jget_num(line, "gap", &dv)) w->p.gap = (int)dv;
        if (jget_num(line, "min_roi_pct", &dv)) w->p.min_roi_pct = (int)dv;
        if (jget_num(line, "motion_thr", &dv)) w->p.motion_thr = (int)dv;
        if (jget_num(line, "confirm_frames", &dv)) w->p.confirm_frames = (int)dv;
        if (jget_num(line, "chroma", &dv)) w->p.chroma = (int)dv;
        if (jget_num(line, "auto_save", &dv)) w->auto_save = ((int)dv) ? 1 : 0;
        if (jget_num(line, "cooldown", &dv)) w->cooldown = (int)dv;
        if (jget_num(line, "keep_alive", &dv)) w->keep_alive = ((int)dv) ? 1 : 0;
        if (jget_num(line, "save_raw", &dv)) w->save_raw = ((int)dv) ? 1 : 0;
        jget_normbox(line, "roi_box", &w->p.roi_box);
        jget_ignboxes(line, &w->p);

        EnterCriticalSection(&wtab);
        for (int i = 0; i < MAXWORKERS; i++) {
            if (!workers[i]) {
                workers[i] = w;
                if (w->keep_alive) worker_start(w);
                w = NULL;
                break;
            }
        }
        LeaveCriticalSection(&wtab);
        if (w) free(w);
    }
    fclose(f);
}

static Worker *get_worker(const char *ip) {
    Worker *w = NULL;
    int created = 0;
    EnterCriticalSection(&wtab);
    for (int i = 0; i < MAXWORKERS; i++)
        if (workers[i] && strcmp(workers[i]->ip, ip) == 0) { w = workers[i]; break; }
    if (!w) {
        for (int i = 0; i < MAXWORKERS && !w; i++)
            if (!workers[i]) {
                w = calloc(1, sizeof(Worker));
                init_default_worker(w, ip);
                workers[i] = w;
                created = 1;
            }
    }
    if (w) {
        if (!w->running) {                       /* เริ่มใหม่หลังหยุดเพราะไม่มีคนดู */
            if (w->hr) { WaitForSingleObject(w->hr, 8000); CloseHandle(w->hr); w->hr = NULL; }
            if (w->hp) { WaitForSingleObject(w->hp, 8000); CloseHandle(w->hp); w->hp = NULL; }
            worker_start(w);
        }
        w->last_access = GetTickCount64();
    }
    LeaveCriticalSection(&wtab);
    if (created) config_save();
    return w;
}

static int remove_worker(const char *ip) {
    Worker *w = NULL;
    EnterCriticalSection(&wtab);
    for (int i = 0; i < MAXWORKERS; i++) {
        if (workers[i] && strcmp(workers[i]->ip, ip) == 0) {
            w = workers[i];
            workers[i] = NULL;
            break;
        }
    }
    LeaveCriticalSection(&wtab);
    if (!w) return 0;
    w->running = 0;
    WakeAllConditionVariable(&w->cv_frame);
    WakeAllConditionVariable(&w->cv_out);
    if (w->hr) { WaitForSingleObject(w->hr, 8000); CloseHandle(w->hr); }
    if (w->hp) { WaitForSingleObject(w->hp, 8000); CloseHandle(w->hp); }
    free(w->jin);
    free(w->out_raw);
    for (int v = 0; v < V_COUNT; v++) free(w->out[v]);
    DeleteCriticalSection(&w->cs);
    free(w);
    config_save();
    return 1;
}

/* ======================================================================
 *  HTTP server
 * ====================================================================== */
static char PUBLIC_DIR[260] = "public";

static int send_all(SOCKET s, const void *data, size_t n) {
    const char *p = (const char *)data;
    while (n) {
        int k = send(s, p, (int)(n > 65536 ? 65536 : n), 0);
        if (k <= 0) return 0;
        p += k; n -= k;
    }
    return 1;
}

static void send_buf(SOCKET s, int code, const char *ctype, const void *body, size_t bl) {
    char h[256];
    int hl = snprintf(h, sizeof(h),
        "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %u\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
        code, code == 200 ? "OK" : "ERR", ctype, (unsigned)bl);
    send_all(s, h, hl);
    if (bl) send_all(s, body, bl);
}

static void send_text(SOCKET s, int code, const char *ctype, const char *body) {
    send_buf(s, code, ctype, body, strlen(body));
}

static int hexval(int c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void url_decode(const char *src, char *dst, size_t dstn) {
    size_t i = 0;
    while (*src && i + 1 < dstn) {
        if (*src == '+') { dst[i++] = ' '; src++; }
        else if (*src == '%' && src[1] && src[2]) {
            int hi = hexval((unsigned char)src[1]), lo = hexval((unsigned char)src[2]);
            if (hi >= 0 && lo >= 0) { dst[i++] = (char)((hi << 4) | lo); src += 3; }
            else dst[i++] = *src++;
        } else {
            dst[i++] = *src++;
        }
    }
    dst[i] = 0;
}

static int qget(const char *q, const char *key, char *out, size_t outn) {
    size_t kl = strlen(key);
    while (q && *q) {
        if (strncmp(q, key, kl) == 0 && q[kl] == '=') {
            const char *v = q + kl + 1;
            size_t i = 0;
            while (*v && *v != '&' && i + 1 < outn) out[i++] = *v++;
            out[i] = 0;
            return 1;
        }
        q = strchr(q, '&');
        if (q) q++;
    }
    return 0;
}

static int valid_ip(const char *ip) {
    size_t n = strlen(ip);
    if (n == 0 || n > 60) return 0;
    for (size_t i = 0; i < n; i++)
        if (!(isalnum((unsigned char)ip[i]) || ip[i] == '.' || ip[i] == '-' || ip[i] == ':')) return 0;
    return 1;
}

static void mb_params_json(MemBuf *m, const Params *p) {
    mb_printf(m, "{\"flat\":%d,\"tol\":%d,\"margin\":%d,\"thr\":%d,\"area\":%d,\"hull\":%d,\"gap\":%d,"
                 "\"min_roi_pct\":%d,\"motion_thr\":%d,\"confirm_frames\":%d,\"chroma\":%d,"
                 "\"roi_box\":[%d,%d,%d,%d],\"ign\":[",
              p->flat, p->tol, p->margin, p->thr, p->area, p->hull, p->gap,
              p->min_roi_pct, p->motion_thr, p->confirm_frames, p->chroma,
              p->roi_box.x0, p->roi_box.y0, p->roi_box.x1, p->roi_box.y1);
    for (int k = 0; k < p->n_ign && k < MAX_IGN; k++)
        mb_printf(m, "%s[%d,%d,%d,%d]", k ? "," : "",
                  p->ign[k].x0, p->ign[k].y0, p->ign[k].x1, p->ign[k].y1);
    mb_printf(m, "]}");
}

static void handle_stream(SOCKET s, Worker *w, int view) {
    int nodelay = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&nodelay, sizeof(nodelay));
    const char *h = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                    "Cache-Control: no-store\r\nConnection: close\r\n\r\n";
    if (!send_all(s, h, strlen(h))) return;
    InterlockedIncrement((volatile LONG *)&w->viewers[view]);
    unsigned last = 0;
    uint8_t *local = NULL; size_t lcap = 0;
    while (w->running) {
        EnterCriticalSection(&w->cs);
        while (w->pseq == last && w->running)
            if (!SleepConditionVariableCS(&w->cv_out, &w->cs, 3000)) break;
        if (w->pseq == last || w->outlen[view] == 0) {
            LeaveCriticalSection(&w->cs);
            w->last_access = GetTickCount64();
            Sleep(20);
            continue;
        }
        last = w->pseq;
        size_t n = w->outlen[view];
        if (n + 128 > lcap) { lcap = (n + 128) * 2; local = realloc(local, lcap); }
        char ph[96];
        int pl = snprintf(ph, sizeof(ph), "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)n);
        memcpy(local, ph, pl);
        memcpy(local + pl, w->out[view], n);
        LeaveCriticalSection(&w->cs);
        w->last_access = GetTickCount64();

        memcpy(local + pl + n, "\r\n", 2);
        if (!send_all(s, local, (size_t)pl + n + 2)) break;
    }
    InterlockedDecrement((volatile LONG *)&w->viewers[view]);
    free(local);
}

static void handle_status(SOCKET s, Worker *w) {
    char name[96], last_ts[40];
    Params p;
    EnterCriticalSection(&w->cs);
    p = w->p;
    Result R = w->res; float fps = w->fps;
    int auto_save = w->auto_save, cooldown = w->cooldown, cap_count = w->cap_count, latched = w->cap_latched;
    int keep_alive = w->keep_alive, save_raw = w->save_raw;
    int line_state = w->line_state, ok_count = w->ok_count, ng_count = w->ng_count;
    int ng_streak = w->ng_streak, ok_streak = w->ok_streak;
    snprintf(name, sizeof(name), "%s", w->name);
    snprintf(last_ts, sizeof(last_ts), "%s", w->last_cap_ts);
    LeaveCriticalSection(&w->cs);

    MemBuf m = {0};
    mb_printf(&m, "{\"online\":%s,\"name\":", w->online ? "true" : "false");
    mb_json_str(&m, name[0] ? name : w->ip);
    mb_printf(&m, ",\"params\":");
    mb_params_json(&m, &p);
    mb_printf(&m, ",\"auto_save\":%d,\"cooldown\":%d,\"keep_alive\":%d,\"save_raw\":%d,"
                  "\"latched\":%d,\"line_state\":%d,\"ng_streak\":%d,\"ok_streak\":%d,"
                  "\"ok_count\":%d,\"ng_count\":%d,\"capture_count\":%d,\"last_cap_ts\":",
              auto_save, cooldown, keep_alive, save_raw, latched, line_state,
              ng_streak, ok_streak, ok_count, ng_count, cap_count);
    mb_json_str(&m, last_ts);
    mb_printf(&m, ",\"objects\":%d,\"roi_pct\":%.1f,\"motion\":%.2f,", R.n, R.roi_pct, R.motion);
    if (R.has_roi) mb_printf(&m, "\"thr\":%.1f,", R.thr);
    else mb_printf(&m, "\"thr\":null,");
    mb_printf(&m, "\"fps\":%.1f,\"boxes\":[", fps);
    for (int k = 0; k < R.n; k++)
        mb_printf(&m, "%s[%d,%d,%d,%d]", k ? "," : "",
                  R.box[k].x, R.box[k].y, R.box[k].w, R.box[k].h);
    mb_printf(&m, "]}");
    send_buf(s, 200, "application/json; charset=utf-8", m.d, m.n);
    free(m.d);
}

static void handle_manual_capture(SOCKET s, Worker *w) {
    uint8_t *copy = NULL, *raw_copy = NULL;
    size_t len = 0, raw_len = 0;
    Result R; char dev_name[96];
    int save_raw_flag = 1;
    EnterCriticalSection(&w->cs);
    len = w->outlen[V_RESULT];
    if (len > 0) {
        copy = malloc(len);
        if (copy) memcpy(copy, w->out[V_RESULT], len);
    }
    save_raw_flag = w->save_raw;
    if (save_raw_flag && w->out_raw_len > 0 && w->out_raw) {
        raw_len = w->out_raw_len;
        raw_copy = malloc(raw_len);
        if (raw_copy) memcpy(raw_copy, w->out_raw, raw_len);
    }
    R = w->res;
    strncpy(dev_name, w->name, sizeof(dev_name) - 1); dev_name[sizeof(dev_name) - 1] = 0;
    LeaveCriticalSection(&w->cs);

    if (!copy || len == 0) {
        free(copy); free(raw_copy);
        send_text(s, 409, "application/json", "{\"error\":\"no frame available\"}");
        return;
    }
    CapRec rec;
    int ok = save_capture(w->ip, dev_name, copy, len, raw_copy, raw_len, &R, 1, &rec);
    free(copy); free(raw_copy);
    if (!ok) {
        send_text(s, 500, "application/json", "{\"error\":\"save failed\"}");
        return;
    }
    EnterCriticalSection(&w->cs);
    w->cap_count++;
    strncpy(w->last_cap_ts, rec.ts, sizeof(w->last_cap_ts) - 1);
    w->last_cap_ts[sizeof(w->last_cap_ts) - 1] = 0;
    LeaveCriticalSection(&w->cs);

    MemBuf m = {0};
    cap_to_json(&m, &rec);
    send_buf(s, 200, "application/json; charset=utf-8", m.d, m.n);
    free(m.d);
}

static void handle_devices_list(SOCKET s) {
    MemBuf m = {0};
    mb_printf(&m, "{\"devices\":[");
    EnterCriticalSection(&wtab);
    int first = 1;
    for (int i = 0; i < MAXWORKERS; i++) {
        Worker *w = workers[i];
        if (!w) continue;
        if (!first) wcb(&m, ",", 1);
        first = 0;
        EnterCriticalSection(&w->cs);
        worker_config_json(&m, w);
        LeaveCriticalSection(&w->cs);
    }
    LeaveCriticalSection(&wtab);
    mb_printf(&m, "]}");
    send_buf(s, 200, "application/json; charset=utf-8", m.d, m.n);
    free(m.d);
}

static void handle_captures_list(SOCKET s, const char *query) {
    char ip_filter[80] = "", lim_s[16] = "";
    if (query) {
        qget(query, "ip", ip_filter, sizeof(ip_filter));
        qget(query, "limit", lim_s, sizeof(lim_s));
    }
    size_t limit = lim_s[0] ? (size_t)atoi(lim_s) : 500;
    if (limit == 0) limit = 500;
    if (limit > 2000) limit = 2000;

    typedef struct { char ip[64]; char name[96]; int count; } DevStat;
    DevStat *devs = NULL; size_t ndev = 0, devcap = 0;

    MemBuf m = {0};
    mb_printf(&m, "{\"items\":[");

    EnterCriticalSection(&cap_cs);
    size_t matched = 0, emitted = 0;
    for (size_t idx = cap_cnt; idx > 0; idx--) {
        const CapRec *r = &cap_recs[idx - 1];
        size_t di = 0;
        for (; di < ndev; di++) if (strcmp(devs[di].ip, r->ip) == 0) break;
        if (di == ndev) {
            if (ndev == devcap) {
                devcap = devcap ? devcap * 2 : 16;
                devs = realloc(devs, devcap * sizeof(DevStat));
            }
            memset(&devs[di], 0, sizeof(DevStat));
            snprintf(devs[di].ip, sizeof(devs[di].ip), "%s", r->ip);
            snprintf(devs[di].name, sizeof(devs[di].name), "%s", r->name[0] ? r->name : r->ip);
            ndev++;
        }
        devs[di].count++;

        if (ip_filter[0] && strcmp(r->ip, ip_filter) != 0) continue;
        matched++;
        if (emitted < limit) {
            if (emitted > 0) wcb(&m, ",", 1);
            cap_to_json(&m, r);
            emitted++;
        }
    }
    size_t total_all = cap_cnt;
    LeaveCriticalSection(&cap_cs);

    /* อัปเดตชื่อเครื่องล่าสุดจาก worker ที่ทำงานอยู่ */
    EnterCriticalSection(&wtab);
    for (size_t di = 0; di < ndev; di++) {
        for (int i = 0; i < MAXWORKERS; i++) {
            if (workers[i] && strcmp(workers[i]->ip, devs[di].ip) == 0 && workers[i]->name[0]) {
                snprintf(devs[di].name, sizeof(devs[di].name), "%s", workers[i]->name);
            }
        }
    }
    LeaveCriticalSection(&wtab);

    mb_printf(&m, "],\"total\":%u,\"total_all\":%u,\"devices\":[", (unsigned)matched, (unsigned)total_all);
    for (size_t di = 0; di < ndev; di++) {
        if (di > 0) wcb(&m, ",", 1);
        mb_printf(&m, "{\"ip\":"); mb_json_str(&m, devs[di].ip);
        mb_printf(&m, ",\"name\":"); mb_json_str(&m, devs[di].name);
        mb_printf(&m, ",\"count\":%d}", devs[di].count);
    }
    mb_printf(&m, "]}");
    free(devs);

    send_buf(s, 200, "application/json; charset=utf-8", m.d, m.n);
    free(m.d);
}

static void handle_capture_file(SOCKET s, const char *name) {
    if (!name || !name[0] || strstr(name, "..") || strchr(name, '/') || strchr(name, '\\')) {
        send_text(s, 403, "text/plain", "forbidden");
        return;
    }
    char fp[2400];
    snprintf(fp, sizeof(fp), "%s/%s", CAPTURES_DIR, name);
    FILE *f = fopen(fp, "rb");
    if (!f) { send_text(s, 404, "text/plain", "Not found"); return; }
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    char *data = malloc(sz > 0 ? (size_t)sz : 1);
    size_t rd = fread(data, 1, (size_t)sz, f);
    fclose(f);
    char h[256];
    int hl = snprintf(h, sizeof(h),
        "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\nCache-Control: public, max-age=86400\r\nConnection: close\r\n\r\n",
        (unsigned)rd);
    send_all(s, h, hl);
    send_all(s, data, rd);
    free(data);
}

static const char *ctype_of(const char *path) {
    const char *e = strrchr(path, '.');
    if (!e) return "application/octet-stream";
    if (!strcmp(e, ".html")) return "text/html; charset=utf-8";
    if (!strcmp(e, ".css")) return "text/css";
    if (!strcmp(e, ".js")) return "text/javascript";
    if (!strcmp(e, ".jpg") || !strcmp(e, ".jpeg")) return "image/jpeg";
    if (!strcmp(e, ".png")) return "image/png";
    return "application/octet-stream";
}

static void handle_static(SOCKET s, const char *path) {
    if (strstr(path, "..")) { send_text(s, 403, "text/plain", "forbidden"); return; }
    char fp[2400];
    snprintf(fp, sizeof(fp), "%s%s", PUBLIC_DIR, strcmp(path, "/") == 0 ? "/index.html" : path);
    FILE *f = fopen(fp, "rb");
    if (!f) { send_text(s, 404, "text/plain", "Not found"); return; }
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    char *data = malloc(sz > 0 ? sz : 1);
    size_t rd = fread(data, 1, sz, f);
    fclose(f);
    char h[256];
    int hl = snprintf(h, sizeof(h), "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %u\r\nConnection: close\r\n\r\n",
                      ctype_of(fp), (unsigned)rd);
    send_all(s, h, hl);
    send_all(s, data, rd);
    free(data);
}

static int clamp_norm(int v) { return v < 0 ? 0 : (v > 1000 ? 1000 : v); }

static int parse_normbox(const char *s, NormBox *b) {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    if (sscanf(s, "%d,%d,%d,%d", &x0, &y0, &x1, &y1) != 4) return 0;
    x0 = clamp_norm(x0); x1 = clamp_norm(x1);
    y0 = clamp_norm(y0); y1 = clamp_norm(y1);
    if (x0 > x1) { int t = x0; x0 = x1; x1 = t; }
    if (y0 > y1) { int t = y0; y0 = y1; y1 = t; }
    b->x0 = x0; b->y0 = y0; b->x1 = x1; b->y1 = y1;
    return 1;
}

static void handle_cam_set(SOCKET s, const char *ip, const char *query) {
    char host[64];
    strncpy(host, ip, sizeof(host) - 1); host[sizeof(host) - 1] = 0;
    char *colon = strchr(host, ':');
    if (colon) *colon = 0;

    char ctrl_addr[80];
    snprintf(ctrl_addr, sizeof(ctrl_addr), "%s:81", host);

    /* กรองเอาเฉพาะพารามิเตอร์ปลอดภัย (ยกเว้น ip) ส่งต่อไปยัง ESP32 พอร์ต 81 */
    char clean_q[512] = "";
    size_t qi = 0;
    const char *p = query;
    while (p && *p && qi + 8 < sizeof(clean_q)) {
        const char *amp = strchr(p, '&');
        size_t seg_len = amp ? (size_t)(amp - p) : strlen(p);
        if (!(seg_len >= 3 && strncmp(p, "ip=", 3) == 0)) {
            if (qi > 0) clean_q[qi++] = '&';
            for (size_t i = 0; i < seg_len && qi + 1 < sizeof(clean_q); i++) {
                char c = p[i];
                if (isalnum((unsigned char)c) || c == '=' || c == '-' || c == '_' || c == '.')
                    clean_q[qi++] = c;
            }
        }
        p = amp ? (amp + 1) : NULL;
    }
    clean_q[qi] = 0;

    SOCKET cs = connect_cam(ctrl_addr);
    if (cs == INVALID_SOCKET) {
        send_text(s, 502, "application/json", "{\"ok\":false,\"error\":\"camera control port 81 unreachable (reflash esp32cam_mjpeg.ino)\"}");
        return;
    }
    char req[768];
    int rl = snprintf(req, sizeof(req), "GET /set?%s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n", clean_q, ctrl_addr);
    send_all(cs, req, (size_t)rl);

    char resp[2048];
    int total = 0;
    while (total < (int)sizeof(resp) - 1) {
        int n = recv(cs, resp + total, (int)sizeof(resp) - 1 - total, 0);
        if (n <= 0) break;
        total += n;
    }
    closesocket(cs);
    resp[total] = 0;
    char *body = strstr(resp, "\r\n\r\n");
    if (body && *(body + 4)) {
        send_text(s, 200, "application/json; charset=utf-8", body + 4);
    } else {
        send_text(s, 502, "application/json", "{\"ok\":false,\"error\":\"empty camera response\"}");
    }
}

static unsigned __stdcall conn_thread(void *arg) {
    SOCKET s = (SOCKET)(UINT_PTR)arg;
    char req[4096];
    int len = 0;
    while (len < (int)sizeof(req) - 1) {
        int n = recv(s, req + len, (int)sizeof(req) - 1 - len, 0);
        if (n <= 0) { closesocket(s); return 0; }
        len += n; req[len] = 0;
        if (strstr(req, "\r\n\r\n")) break;
    }
    char method[8], target[2048];
    if (sscanf(req, "%7s %2047s", method, target) != 2) { closesocket(s); return 0; }

    char *query = strchr(target, '?');
    if (query) { *query++ = 0; }
    char ip[80] = "", tmp[1024], dec[1024];

    if (!strcmp(target, "/api/devices")) {
        handle_devices_list(s);
    } else if (!strcmp(target, "/api/device_delete")) {
        if (!query || !qget(query, "ip", ip, sizeof(ip)) || !valid_ip(ip)) {
            send_text(s, 400, "application/json", "{\"error\":\"bad ip\"}");
        } else {
            int ok = remove_worker(ip);
            send_text(s, 200, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
        }
    } else if (!strcmp(target, "/api/cam_set")) {
        if (!query || !qget(query, "ip", ip, sizeof(ip)) || !valid_ip(ip)) {
            send_text(s, 400, "application/json", "{\"error\":\"bad ip\"}");
        } else {
            handle_cam_set(s, ip, query);
        }
    } else if (!strcmp(target, "/stream") || !strcmp(target, "/api/status") ||
               !strcmp(target, "/api/set") || !strcmp(target, "/api/capture") ||
               !strcmp(target, "/api/rearm")) {
        if (!query || !qget(query, "ip", ip, sizeof(ip)) || !valid_ip(ip)) {
            send_text(s, 400, "application/json", "{\"error\":\"bad ip\"}");
            closesocket(s); return 0;
        }
        Worker *w = get_worker(ip);
        if (!w) { send_text(s, 503, "application/json", "{\"error\":\"too many cameras\"}"); closesocket(s); return 0; }

        if (!strcmp(target, "/api/rearm")) {
            int rst = qget(query, "reset_counts", tmp, sizeof(tmp)) && atoi(tmp) != 0;
            EnterCriticalSection(&w->cs);
            w->cap_latched = 0;
            w->clear_since_ms = 0;
            w->ng_streak = 0;
            w->ok_streak = 0;
            if (rst) { w->ok_count = 0; w->ng_count = 0; w->unit_status = 0; }
            LeaveCriticalSection(&w->cs);
            send_text(s, 200, "application/json", "{\"ok\":true,\"latched\":0}");
        } else if (!strcmp(target, "/api/set")) {
            int changed = 0;
            EnterCriticalSection(&w->cs);
            if (qget(query, "flat", tmp, sizeof(tmp)))      { w->p.flat = atoi(tmp); changed = 1; }
            if (qget(query, "tol", tmp, sizeof(tmp)))       { w->p.tol = atoi(tmp); changed = 1; }
            if (qget(query, "margin", tmp, sizeof(tmp)))    { w->p.margin = atoi(tmp); changed = 1; }
            if (qget(query, "thr", tmp, sizeof(tmp)))       { w->p.thr = atoi(tmp); changed = 1; }
            if (qget(query, "area", tmp, sizeof(tmp)))      { w->p.area = atoi(tmp); changed = 1; }
            if (qget(query, "hull", tmp, sizeof(tmp)))      { w->p.hull = atoi(tmp) ? 1 : 0; changed = 1; }
            if (qget(query, "gap", tmp, sizeof(tmp))) {
                int v = atoi(tmp); if (v < 0) v = 0; if (v > 30) v = 30;
                w->p.gap = v; changed = 1;
            }
            if (qget(query, "min_roi_pct", tmp, sizeof(tmp))) {
                int v = atoi(tmp); if (v < 0) v = 0; if (v > 95) v = 95;
                w->p.min_roi_pct = v; changed = 1;
            }
            if (qget(query, "motion_thr", tmp, sizeof(tmp))) {
                int v = atoi(tmp); if (v < 0) v = 0; if (v > 100) v = 100;
                w->p.motion_thr = v; changed = 1;
            }
            if (qget(query, "confirm_frames", tmp, sizeof(tmp))) {
                int v = atoi(tmp); if (v < 1) v = 1; if (v > 20) v = 20;
                w->p.confirm_frames = v; changed = 1;
            }
            if (qget(query, "chroma", tmp, sizeof(tmp))) {
                int v = atoi(tmp); if (v < 0) v = 0; if (v > 100) v = 100;
                w->p.chroma = v; changed = 1;
            }
            if (qget(query, "roi_box", tmp, sizeof(tmp))) {
                url_decode(tmp, dec, sizeof(dec));
                if (!dec[0] || !strcmp(dec, "clear") || !strcmp(dec, "0,0,0,0")) {
                    w->p.roi_box = (NormBox){0, 0, 0, 0};
                } else {
                    NormBox nb;
                    if (parse_normbox(dec, &nb)) w->p.roi_box = nb;
                }
                changed = 1;
            }
            if (qget(query, "ign", tmp, sizeof(tmp))) {
                url_decode(tmp, dec, sizeof(dec));
                w->p.n_ign = 0;
                if (dec[0] && strcmp(dec, "clear") != 0) {
                    char *tok = dec;
                    while (tok && *tok && w->p.n_ign < MAX_IGN) {
                        char *sep = strchr(tok, ';');
                        if (sep) *sep = 0;
                        NormBox nb;
                        if (parse_normbox(tok, &nb) && nb.x1 > nb.x0 + 4 && nb.y1 > nb.y0 + 4)
                            w->p.ign[w->p.n_ign++] = nb;
                        tok = sep ? (sep + 1) : NULL;
                    }
                }
                changed = 1;
            }
            if (qget(query, "auto_save", tmp, sizeof(tmp))) { w->auto_save = atoi(tmp) ? 1 : 0; changed = 1; }
            if (qget(query, "keep_alive", tmp, sizeof(tmp))){ w->keep_alive = atoi(tmp) ? 1 : 0; changed = 1; }
            if (qget(query, "save_raw", tmp, sizeof(tmp)))  { w->save_raw = atoi(tmp) ? 1 : 0; changed = 1; }
            if (qget(query, "cooldown", tmp, sizeof(tmp))) {
                int cd = atoi(tmp);
                if (cd < 1) cd = 1;
                if (cd > 300) cd = 300;
                w->cooldown = cd; changed = 1;
            }
            if (qget(query, "name", tmp, sizeof(tmp))) {
                url_decode(tmp, w->name, sizeof(w->name));
                changed = 1;
            }
            MemBuf m = {0};
            worker_config_json(&m, w);
            LeaveCriticalSection(&w->cs);
            if (changed) config_save();
            send_buf(s, 200, "application/json; charset=utf-8", m.d, m.n);
            free(m.d);
        } else if (!strcmp(target, "/api/status")) {
            handle_status(s, w);
        } else if (!strcmp(target, "/api/capture")) {
            handle_manual_capture(s, w);
        } else {
            int view = V_RESULT;
            char vn[16];
            if (qget(query, "view", vn, sizeof(vn)))
                for (int v = 0; v < V_COUNT; v++) if (!strcmp(vn, VIEW_NAMES[v])) view = v;
            handle_stream(s, w, view);
        }
    } else if (!strcmp(target, "/api/captures")) {
        handle_captures_list(s, query);
    } else if (!strcmp(target, "/api/capture_delete")) {
        char id[96] = "", ipf[80] = "", all_s[8] = "";
        if (query) {
            qget(query, "id", id, sizeof(id));
            qget(query, "ip", ipf, sizeof(ipf));
            qget(query, "all", all_s, sizeof(all_s));
        }
        size_t rem = 0;
        int del = delete_captures(id, ipf, atoi(all_s) ? 1 : 0, &rem);
        /* รีเฟรช count บน worker ที่เปิดอยู่ */
        EnterCriticalSection(&wtab);
        for (int i = 0; i < MAXWORKERS; i++) {
            if (workers[i]) {
                char lts[32];
                int cnt = captures_count_for_ip(workers[i]->ip, lts, sizeof(lts));
                EnterCriticalSection(&workers[i]->cs);
                workers[i]->cap_count = cnt;
                strncpy(workers[i]->last_cap_ts, lts, sizeof(workers[i]->last_cap_ts) - 1);
                workers[i]->last_cap_ts[sizeof(workers[i]->last_cap_ts) - 1] = 0;
                LeaveCriticalSection(&workers[i]->cs);
            }
        }
        LeaveCriticalSection(&wtab);
        char resp[96];
        snprintf(resp, sizeof(resp), "{\"deleted\":%d,\"remaining\":%u}", del, (unsigned)rem);
        send_text(s, 200, "application/json", resp);
    } else if (strncmp(target, "/captures/", 10) == 0) {
        handle_capture_file(s, target + 10);
    } else {
        handle_static(s, target);
    }
    closesocket(s);
    return 0;
}

int main(int argc, char **argv) {
    SetConsoleOutputCP(CP_UTF8);
    int port = 3000;
    if (argc > 1) port = atoi(argv[1]);
    if (argc > 2) { strncpy(PUBLIC_DIR, argv[2], sizeof(PUBLIC_DIR) - 1); }

    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) { fprintf(stderr, "WSAStartup failed\n"); return 1; }
    InitializeCriticalSection(&wtab);
    captures_init();
    config_init();

    SOCKET ls = socket(AF_INET, SOCK_STREAM, 0);
    int yes = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char *)&yes, sizeof(yes));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons((u_short)port);
    if (bind(ls, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(ls, 16) != 0) {
        fprintf(stderr, "bind/listen port %d ไม่ได้\n", port);
        return 1;
    }
    printf("ESP32-CAM Detection Server (C) เปิดแล้ว: http://localhost:%d  (public=%s, captures=%u)\n",
           port, PUBLIC_DIR, (unsigned)cap_cnt);
    fflush(stdout);
    for (;;) {
        SOCKET c = accept(ls, NULL, NULL);
        if (c == INVALID_SOCKET) continue;
        HANDLE h = (HANDLE)_beginthreadex(NULL, 0, conn_thread, (void *)(UINT_PTR)c, 0, NULL);
        if (h) CloseHandle(h); else closesocket(c);
    }
    return 0;
}
