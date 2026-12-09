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
#define MAXWORKERS 8
#define IDLE_MS 15000   /* ไม่มีคนดูเกินนี้ -> หยุดดึงภาพจากกล้อง (กล้องรองรับผู้ดูทีละ 1) */

/* ======================================================================
 *  ตัวตรวจจับ (พอร์ตจาก Python/OpenCV)
 * ====================================================================== */
typedef struct { int flat, tol, margin, thr, area, hull; } Params;
typedef struct { int x, y, w, h; } Box;
typedef struct {
    int n; Box box[MAXOBJ];
    float roi_pct, thr; int has_roi, dom;
} Result;

typedef struct {
    int W, H, cap;
    uint8_t *gray, *gb, *flatm, *cand, *tmpb, *roi, *vis, *g2, *dif, *dmask;
    uint32_t *I1, *I2, *stk;
} Det;

static void det_free(Det *d) {
    free(d->gray); free(d->gb); free(d->flatm); free(d->cand); free(d->tmpb);
    free(d->roi); free(d->vis); free(d->g2); free(d->dif); free(d->dmask);
    free(d->I1); free(d->I2); free(d->stk);
    memset(d, 0, sizeof(*d));
}

static int det_alloc(Det *d, int W, int H) {
    if (d->W == W && d->H == H && d->gray) return 1;
    det_free(d);
    int N = W * H;
    d->W = W; d->H = H; d->cap = N;
    d->gray = malloc(N); d->gb = malloc(N); d->flatm = malloc(N); d->cand = malloc(N);
    d->tmpb = malloc(N); d->roi = malloc(N); d->vis = malloc(N); d->g2 = malloc(N);
    d->dif = malloc(N); d->dmask = malloc(N);
    d->I1 = malloc((size_t)(W + 1) * (H + 1) * 4);
    d->I2 = malloc((size_t)(W + 1) * (H + 1) * 4);
    d->stk = malloc((size_t)N * 4);
    return d->gray && d->gb && d->flatm && d->cand && d->tmpb && d->roi && d->vis &&
           d->g2 && d->dif && d->dmask && d->I1 && d->I2 && d->stk;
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

static void det_run(Det *d, const uint8_t *rgb, int W, int H, const Params *p, Result *R) {
    memset(R, 0, sizeof(*R));
    R->dom = -1;
    if (!det_alloc(d, W, H)) return;
    int N = W * H, area;
    memset(d->roi, 0, N);
    memset(d->dmask, 0, N);

    for (int i = 0; i < N; i++)
        d->gray[i] = (uint8_t)((rgb[3 * i] * 299 + rgb[3 * i + 1] * 587 + rgb[3 * i + 2] * 114) / 1000);

    /* 1) blur 5x5 + integral */
    integral_img(d, d->gray, d->I1, 0);
    integral_img(d, d->gray, d->I2, 1);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            uint32_t s = boxsum(d, d->I1, x, y, 2, &area);
            d->gb[y * W + x] = (uint8_t)(s / area);
        }

    /* 2) พื้นที่เรียบ: local std 9x9 < flat */
    float lim = (float)p->flat * p->flat;
    int flatCount = 0;
    uint32_t hist[256] = {0};
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int a;
            uint32_t s1 = boxsum(d, d->I1, x, y, 4, &a);
            uint32_t s2 = boxsum(d, d->I2, x, y, 4, &a);
            float m = (float)s1 / a;
            float var = (float)s2 / a - m * m;
            uint8_t f = var < lim;
            d->flatm[y * W + x] = f;
            if (f) { hist[d->gb[y * W + x]]++; flatCount++; }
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
        d->cand[i] = (d->flatm[i] && df <= p->tol) ? 1 : 0;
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

    int roiCnt = 0;
    for (int i = 0; i < N; i++) roiCnt += d->roi[i];
    if (roiCnt == 0) return;
    R->has_roi = 1;
    R->roi_pct = 100.0f * roiCnt / N;

    /* 6) พื้นหลังประมาณจากค่าเฉลี่ยหน้าต่างใหญ่ */
    for (int i = 0; i < N; i++) d->g2[i] = d->roi[i] ? d->gb[i] : (uint8_t)dom;
    integral_img(d, d->g2, d->I1, 0);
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
            int df = (int)d->g2[i] - bg; if (df < 0) df = -df;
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

    for (int i = 0; i < N; i++) d->dmask[i] = (d->roi[i] && d->dif[i] > thr) ? 1 : 0;
    morph(d, d->dmask, 2, 1); morph(d, d->dmask, 2, 0);
    morph(d, d->dmask, 2, 0); morph(d, d->dmask, 2, 1);
    for (int i = 0; i < N; i++) if (!d->roi[i]) d->dmask[i] = 0;

    /* 8) รวมเป็นวัตถุ */
    memset(d->vis, 0, N);
    for (int i = 0; i < N && R->n < MAXOBJ; i++)
        if (d->dmask[i] && !d->vis[i]) {
            Blob b = flood(d, d->dmask, 1, d->vis, i);
            if (b.n >= p->area) {
                Box bx = {b.x0, b.y0, b.x1 - b.x0 + 1, b.y1 - b.y0 + 1};
                R->box[R->n++] = bx;
            }
        }
}

/* ---------------- วาดผลลง RGB ---------------- */
static void put(uint8_t *rgb, int W, int H, int x, int y, int r, int g, int b) {
    if (x < 0 || y < 0 || x >= W || y >= H) return;
    uint8_t *q = rgb + 3 * (y * W + x);
    q[0] = (uint8_t)r; q[1] = (uint8_t)g; q[2] = (uint8_t)b;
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
    int auto_save, cooldown;
    int prev_objects;
    int cap_latched;
    ULONGLONG last_cap_ms, clear_since_ms;
    int cap_count;
    char last_cap_ts[40];
    CRITICAL_SECTION cs;
    CONDITION_VARIABLE cv_frame, cv_out;
    uint8_t *jin; size_t jin_len, jin_cap; unsigned fseq;
    uint8_t *out[V_COUNT]; size_t outlen[V_COUNT], outcap[V_COUNT]; unsigned pseq;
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
    LeaveCriticalSection(&cap_cs);

    char fp[260];
    snprintf(fp, sizeof(fp), "%s/%s", CAPTURES_DIR, r.file);
    FILE *imgf = fopen(fp, "wb");
    if (!imgf) return 0;
    size_t wr = fwrite(jpg, 1, jpg_len, imgf);
    fclose(imgf);
    if (wr != jpg_len) { DeleteFileA(fp); return 0; }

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
            char fp[260];
            snprintf(fp, sizeof(fp), "%s/%s", CAPTURES_DIR, cap_recs[i].file);
            DeleteFileA(fp);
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
        if (GetTickCount64() - w->last_access > IDLE_MS) { w->running = 0; break; }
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
        int do_cap = 0;
        char dev_name[96];
        EnterCriticalSection(&w->cs);
        snprintf(dev_name, sizeof(dev_name), "%s", w->name);
        if (R.n > 0) {
            w->clear_since_ms = 0;
            if (w->auto_save && !w->cap_latched) {
                do_cap = 1;
                w->cap_latched = 1;
                w->last_cap_ms = now;
            }
        } else {
            if (w->clear_since_ms == 0) w->clear_since_ms = now;
            else if (now - w->clear_since_ms >= 1500ULL) {
                w->cap_latched = 0;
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
        w->res = R; w->fps = fps;
        w->pseq++;
        LeaveCriticalSection(&w->cs);
        WakeAllConditionVariable(&w->cv_out);
        if (do_cap && mb[V_RESULT].n > 0) {
            CapRec rec;
            if (save_capture(w->ip, dev_name, mb[V_RESULT].d, mb[V_RESULT].n, &R, 0, &rec)) {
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

static Worker *get_worker(const char *ip) {
    Worker *w = NULL;
    EnterCriticalSection(&wtab);
    for (int i = 0; i < MAXWORKERS; i++)
        if (workers[i] && strcmp(workers[i]->ip, ip) == 0) { w = workers[i]; break; }
    if (!w) {
        for (int i = 0; i < MAXWORKERS && !w; i++)
            if (!workers[i]) {
                w = calloc(1, sizeof(Worker));
                strncpy(w->ip, ip, sizeof(w->ip) - 1);
                w->p.flat = 8; w->p.tol = 100; w->p.margin = 0; w->p.thr = 0; w->p.area = 100; w->p.hull = 1;
                w->auto_save = 1; w->cooldown = 5;
                w->cap_count = captures_count_for_ip(ip, w->last_cap_ts, sizeof(w->last_cap_ts));
                InitializeCriticalSection(&w->cs);
                InitializeConditionVariable(&w->cv_frame);
                InitializeConditionVariable(&w->cv_out);
                workers[i] = w;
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
    return w;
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

static void params_json(const Params *p, char *o, size_t n) {
    snprintf(o, n, "{\"flat\":%d,\"tol\":%d,\"margin\":%d,\"thr\":%d,\"area\":%d,\"hull\":%d}",
             p->flat, p->tol, p->margin, p->thr, p->area, p->hull);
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
    char pj[160], name[96], last_ts[40];
    EnterCriticalSection(&w->cs);
    params_json(&w->p, pj, sizeof(pj));
    Result R = w->res; float fps = w->fps;
    int auto_save = w->auto_save, cooldown = w->cooldown, cap_count = w->cap_count, latched = w->cap_latched;
    snprintf(name, sizeof(name), "%s", w->name);
    snprintf(last_ts, sizeof(last_ts), "%s", w->last_cap_ts);
    LeaveCriticalSection(&w->cs);

    MemBuf m = {0};
    mb_printf(&m, "{\"online\":%s,\"name\":", w->online ? "true" : "false");
    mb_json_str(&m, name[0] ? name : w->ip);
    mb_printf(&m, ",\"params\":%s,\"auto_save\":%d,\"cooldown\":%d,\"latched\":%d,\"capture_count\":%d,\"last_cap_ts\":",
              pj, auto_save, cooldown, latched, cap_count);
    mb_json_str(&m, last_ts);
    mb_printf(&m, ",\"objects\":%d,\"roi_pct\":%.1f,", R.n, R.roi_pct);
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
    uint8_t *copy = NULL; size_t len = 0;
    Result R; char dev_name[96];
    EnterCriticalSection(&w->cs);
    len = w->outlen[V_RESULT];
    if (len > 0) {
        copy = malloc(len);
        if (copy) memcpy(copy, w->out[V_RESULT], len);
    }
    R = w->res;
    strncpy(dev_name, w->name, sizeof(dev_name) - 1); dev_name[sizeof(dev_name) - 1] = 0;
    LeaveCriticalSection(&w->cs);

    if (!copy || len == 0) {
        free(copy);
        send_text(s, 409, "application/json", "{\"error\":\"no frame available\"}");
        return;
    }
    CapRec rec;
    int ok = save_capture(w->ip, dev_name, copy, len, &R, 1, &rec);
    free(copy);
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
    char fp[1300];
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
    char fp[1400];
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
    char method[8], target[1024];
    if (sscanf(req, "%7s %1023s", method, target) != 2) { closesocket(s); return 0; }

    char *query = strchr(target, '?');
    if (query) { *query++ = 0; }
    char ip[80] = "", tmp[320];

    if (!strcmp(target, "/stream") || !strcmp(target, "/api/status") ||
        !strcmp(target, "/api/set") || !strcmp(target, "/api/capture") ||
        !strcmp(target, "/api/rearm")) {
        if (!query || !qget(query, "ip", ip, sizeof(ip)) || !valid_ip(ip)) {
            send_text(s, 400, "application/json", "{\"error\":\"bad ip\"}");
            closesocket(s); return 0;
        }
        Worker *w = get_worker(ip);
        if (!w) { send_text(s, 503, "application/json", "{\"error\":\"too many cameras\"}"); closesocket(s); return 0; }

        if (!strcmp(target, "/api/rearm")) {
            EnterCriticalSection(&w->cs);
            w->cap_latched = 0;
            w->clear_since_ms = 0;
            LeaveCriticalSection(&w->cs);
            send_text(s, 200, "application/json", "{\"ok\":true,\"latched\":0}");
        } else if (!strcmp(target, "/api/set")) {
            EnterCriticalSection(&w->cs);
            if (qget(query, "flat", tmp, sizeof(tmp)))      w->p.flat = atoi(tmp);
            if (qget(query, "tol", tmp, sizeof(tmp)))       w->p.tol = atoi(tmp);
            if (qget(query, "margin", tmp, sizeof(tmp)))    w->p.margin = atoi(tmp);
            if (qget(query, "thr", tmp, sizeof(tmp)))       w->p.thr = atoi(tmp);
            if (qget(query, "area", tmp, sizeof(tmp)))      w->p.area = atoi(tmp);
            if (qget(query, "hull", tmp, sizeof(tmp)))      w->p.hull = atoi(tmp) ? 1 : 0;
            if (qget(query, "auto_save", tmp, sizeof(tmp))) w->auto_save = atoi(tmp) ? 1 : 0;
            if (qget(query, "cooldown", tmp, sizeof(tmp))) {
                int cd = atoi(tmp);
                if (cd < 1) cd = 1;
                if (cd > 300) cd = 300;
                w->cooldown = cd;
            }
            if (qget(query, "name", tmp, sizeof(tmp))) {
                url_decode(tmp, w->name, sizeof(w->name));
            }
            MemBuf m = {0};
            mb_printf(&m, "{\"flat\":%d,\"tol\":%d,\"margin\":%d,\"thr\":%d,\"area\":%d,\"hull\":%d,\"auto_save\":%d,\"cooldown\":%d,\"name\":",
                      w->p.flat, w->p.tol, w->p.margin, w->p.thr, w->p.area, w->p.hull, w->auto_save, w->cooldown);
            mb_json_str(&m, w->name[0] ? w->name : w->ip);
            wcb(&m, "}", 1);
            LeaveCriticalSection(&w->cs);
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
