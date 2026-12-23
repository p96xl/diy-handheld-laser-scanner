// How fast does the phone do the scanner's image steps natively?  Same steps as realscan.py / dottrack.py:
// JPEG (gray only) -> dots -> rectify + laser lines -> stereo points, checked against the PC's own answers.
// NOT included: the rig pose.     procbench data.txt bundle.bin [seconds of the paced 50 Hz run]
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <jpeglib.h>
#define MAXW 1280
#define MAXH 800
#define PK 24
#define BLK 16                                   // rectified in blocks of 16 px, dark blocks skipped
#define TL 5                                     // 32 px tiles for the brightness map
static int W, H, NF; static double Q[16], F, BASE, SIGN, Z0, Z1, PCMS; static int TH, SEG, PEAK, AR0, AR1, R0, R1, RMAX;
static uint8_t *bin; static int16_t *m1[2]; static uint16_t *m2[2]; static int32_t wt[1024][4];
static uint16_t *blkbox[2];                      // per block: tile x0,y0,x1,y1 of its source area
typedef struct { long a[2], al[2]; int dots[2], laser, pts; double delta, mean[3]; } Fr; static Fr *fr;
typedef struct { uint8_t g[MAXW * MAXH], r[MAXW * MAXH], seen[MAXW * MAXH]; int st[MAXW * MAXH], px[MAXW * MAXH]; uint8_t tile[64 * 64];
  float pk[MAXH][PK]; uint8_t np[MAXH]; int nd; float dx[256], dy[256]; double tj, td, tl; } Work;
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

static int decode(Work *w, const uint8_t *p, long n) {
  struct jpeg_decompress_struct c; struct jpeg_error_mgr e; c.err = jpeg_std_error(&e); jpeg_create_decompress(&c); jpeg_mem_src(&c, p, n);
  jpeg_read_header(&c, 1); c.out_color_space = JCS_GRAYSCALE; jpeg_start_decompress(&c); if ((int)c.output_width != W || (int)c.output_height != H) exit(3);
  while (c.output_scanline < c.output_height) { JSAMPROW r[8]; for (int i = 0; i < 8; i++) r[i] = w->g + (size_t)W * (c.output_scanline + i < (unsigned)H ? c.output_scanline + i : H - 1); jpeg_read_scanlines(&c, r, 8); }
  jpeg_finish_decompress(&c); jpeg_destroy_decompress(&c); return 0; }
static inline int max16(const uint8_t *p) { uint8_t m = 0; for (int i = 0; i < 16; i++) m = p[i] > m ? p[i] : m; return m; }
static void dots(Work *w) {
  const uint8_t *g = w->g; int nt = 0; w->nd = 0;
  for (int y = 0; y < H; y++) for (int bx = 0; bx < W; bx += 16) { if (max16(g + y * W + bx) <= SEG) continue;
    for (int x = bx; x < bx + 16; x++) { int i = y * W + x; if (g[i] <= SEG || w->seen[i]) continue;
      int sp = 0, x0 = W, x1 = 0, y0 = H, y1 = 0, mx = 0, s = nt; w->st[sp++] = i; w->seen[i] = 1;
      while (sp) { int p = w->st[--sp], X = p % W, Y = p / W; w->px[nt++] = p; if (X < x0) x0 = X; if (X > x1) x1 = X; if (Y < y0) y0 = Y; if (Y > y1) y1 = Y; if (g[p] > mx) mx = g[p];
        for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) { int a = X + dx, b = Y + dy; if (a < 0 || b < 0 || a >= W || b >= H) continue; int q = b * W + a; if (!w->seen[q] && g[q] > SEG) { w->seen[q] = 1; w->st[sp++] = q; } } }
      int bw = x1 - x0 + 1, bh = y1 - y0 + 1, ar = nt - s; double as = (double)bw / bh;
      if (ar < AR0 || ar > AR1 || (double)ar / (bw * bh) < .45 || !(as > .33 && as < 3) || mx < PEAK) continue;
      if (x0 < R1 || y0 < R1 || x0 + bw + R1 > W || y0 + bh + R1 > H) continue;
      int ww = bw + 2 * R1, hh = bh + 2 * R1; uint8_t *in = calloc(1, (size_t)ww * hh); double sx = 0, sy = 0, sw = 0;
      for (int k = s; k < nt; k++) { int p = w->px[k], X = p % W, Y = p / W, v = g[p] - SEG; sx += (double)v * X; sy += (double)v * Y; sw += v; int cx = X - x0 + R1, cy = Y - y0 + R1;
        for (int yy = cy - R0 < 0 ? 0 : cy - R0; yy <= cy + R0 && yy < hh; yy++) for (int xx = cx - R0 < 0 ? 0 : cx - R0; xx <= cx + R0 && xx < ww; xx++) in[yy * ww + xx] = 1; }
      int bad = 0; for (int yy = 0; yy < hh; yy++) for (int xx = 0; xx < ww; xx++) if (!in[yy * ww + xx] && g[(y0 - R1 + yy) * W + x0 - R1 + xx] > SEG) bad++;
      free(in); if (bad <= RMAX && w->nd < 256) { w->dx[w->nd] = sx / sw; w->dy[w->nd++] = sy / sw; } } }
  for (int k = 0; k < nt; k++) w->seen[w->px[k]] = 0; }
static inline int at(const uint8_t *g, int x, int y) { return x >= 0 && y >= 0 && x < W && y < H ? g[y * W + x] : 0; }
static void laser(Work *w, int c) {                                    // rectify (only near light) + per-row sub-pixel peaks
  const uint8_t *g = w->g; int tw = (W + 31) >> TL, nb = W / BLK; memset(w->tile, 0, sizeof w->tile);
  for (int y = 0; y < H; y++) { uint8_t *t = w->tile + (y >> TL) * tw; for (int x = 0; x < W; x += 16) { int m = max16(g + y * W + x); if (m > t[x >> TL]) t[x >> TL] = m; } }
  for (int y = 0; y < H; y++) { w->np[y] = 0; uint8_t need[MAXW / BLK + 2] = {0}; int any = 0;
    for (int b = 0; b < nb; b++) { const uint16_t *q = blkbox[c] + 4 * (y * nb + b); int hit = 0; for (int ty = q[1]; ty <= q[3] && !hit; ty++) for (int tx = q[0]; tx <= q[2]; tx++) if (w->tile[ty * tw + tx] >= TH) { hit = 1; break; }
      if (hit) { need[b] = need[b + 1] = need[b + 2] = 1; any = 1; } }          // need[] is shifted by one: block b +- 1
    if (!any) continue;
    uint8_t *r = w->r + y * W; memset(r, 0, W); const int16_t *a = m1[c] + 2 * y * W; const uint16_t *f = m2[c] + y * W; int mx = 0;
    for (int b = 0; b < nb; b++) if (need[b + 1]) for (int x = b * BLK; x < (b + 1) * BLK; x++) { int X = a[2 * x], Y = a[2 * x + 1]; const int32_t *k = wt[f[x] & 1023]; int v;
      if (X >= 0 && Y >= 0 && X < W - 1 && Y < H - 1) { const uint8_t *p = g + Y * W + X; v = p[0] * k[0] + p[1] * k[1] + p[W] * k[2] + p[W + 1] * k[3]; }
      else v = at(g, X, Y) * k[0] + at(g, X + 1, Y) * k[1] + at(g, X, Y + 1) * k[2] + at(g, X + 1, Y + 1) * k[3];
      r[x] = (v + 512) >> 10; if (r[x] > mx) mx = r[x]; }
    if (mx < TH) continue;
    uint8_t s[MAXW + 8], *z = s + 4; memset(s, 0, sizeof s); for (int x = 2; x < W - 2; x++) z[x] = (r[x - 2] + 4 * r[x - 1] + 6 * r[x] + 4 * r[x + 1] + r[x + 2] + 8) >> 4;
    z[0] = (6 * r[0] + 8 * r[1] + 2 * r[2] + 8) >> 4; z[1] = (4 * r[0] + 7 * r[1] + 4 * r[2] + r[3] + 8) >> 4; z[W - 1] = (6 * r[W - 1] + 8 * r[W - 2] + 2 * r[W - 3] + 8) >> 4; z[W - 2] = (4 * r[W - 1] + 7 * r[W - 2] + 4 * r[W - 3] + r[W - 4] + 8) >> 4;
    float px[PK * 8]; int val[PK * 8], n = 0;
    for (int bx = 0; bx < W; bx += 16) { if (max16(z + bx) < TH) continue; for (int x = bx < 2 ? 2 : bx; x < bx + 16 && x < W - 2; x++) { int v = z[x]; if (v < TH) continue; int ok = 1; for (int k = -4; k <= 4; k++) if (z[x + k] > v) { ok = 0; break; } if (!ok) continue;
      int mn = 255; for (int k = -2; k <= 2; k++) if (z[x + k] < mn) mn = z[x + k]; double S = 0, q = 0; for (int k = -2; k <= 2; k++) { int t = z[x + k] - mn; S += t; q += t * k; } if (n < PK * 8) { px[n] = x + q / (S > 1e-6 ? S : 1e-6); val[n++] = v; } } }
    uint8_t close[PK * 8], keep[PK * 8]; for (int i = 0; i < n; i++) { keep[i] = 1; close[i] = i + 1 < n && px[i + 1] - px[i] < 12; }
    for (int i = 0; i + 1 < n; i++) if (close[i]) { keep[i] = 0; if (val[i + 1] <= val[i]) { px[i + 1] = px[i]; val[i + 1] = val[i]; } }
    int m = 0; for (int i = 0; i < n; i++) if (keep[i] && m < PK) w->pk[y][m++] = px[i]; w->np[y] = m; } }
static int points(Work *A, Work *B, double delta, double *mean) {
  double dmin = F * BASE / Z1, dmax = F * BASE / Z0; static __thread float P[MAXH * 4][3]; int n = 0; int sh = 0; double s = F * delta;
  for (int y = 0; y < H; y++) { int ys = y; if (delta) { ys = -1; for (int k = (int)floor(y - s) - 1; k <= (int)floor(y - s) + 2; k++) if (k >= 0 && k < H && (int)rint(k + s) == y) { ys = k; } } (void)sh;
    if (ys < 0) continue; int na = A->np[y]; if (!na || na > 4 || na != B->np[ys]) continue;
    for (int i = 0; i < na; i++) { double x = A->pk[y][i], d = x - B->pk[ys][i], sd = d * SIGN; if (!(sd > dmin && sd < dmax)) continue; double q[4]; for (int k = 0; k < 4; k++) q[k] = Q[4 * k] * x + Q[4 * k + 1] * y + Q[4 * k + 2] * d + Q[4 * k + 3];
      for (int k = 0; k < 3; k++) P[n][k] = q[k] / q[3]; n++; } }
  double neg = 0; for (int i = 0; i < n; i++) neg += P[i][2] < 0; double sg = neg * 2 > n ? -1 : 1;
  for (int k = 0; k < 3; k++) { double t = 0; for (int i = 0; i < n; i++) t += P[i][k]; mean[k] = n ? sg * t / n : 0; } return n; }
static void one(Work *w, int f, int c) { double t0 = now(); decode(w, bin + fr[f].a[c], fr[f].al[c]); double t1 = now(); dots(w); double t2 = now(); if (fr[f].laser) laser(w, c); double t3 = now(); w->tj += t1 - t0; w->td += t2 - t1; w->tl += t3 - t2; }
// camera B's own thread
static Work *wk[2]; static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER; static pthread_cond_t cv = PTHREAD_COND_INITIALIZER; static int job = -1, done = 1, quit;
static void *thrB(void *u) { (void)u; for (;;) { pthread_mutex_lock(&mu); while (job < 0 && !quit) pthread_cond_wait(&cv, &mu); int f = job; job = -1; pthread_mutex_unlock(&mu); if (f < 0) return 0; one(wk[1], f, 1); pthread_mutex_lock(&mu); done = 1; pthread_cond_broadcast(&cv); pthread_mutex_unlock(&mu); } }
typedef struct { int ok, nd, pts, ref, nl; double err; } Chk;
static void pair(int f, int par, Chk *k) {
  if (par) { pthread_mutex_lock(&mu); done = 0; job = f; pthread_cond_broadcast(&cv); pthread_mutex_unlock(&mu); one(wk[0], f, 0); pthread_mutex_lock(&mu); while (!done) pthread_cond_wait(&cv, &mu); pthread_mutex_unlock(&mu); }
  else { one(wk[0], f, 0); one(wk[1], f, 1); }
  for (int c = 0; c < 2; c++) { k->nd++; k->ok += wk[c]->nd == fr[f].dots[c]; }
  if (fr[f].laser) { double m[3]; int n = points(wk[0], wk[1], fr[f].delta, m); k->pts += n; k->ref += fr[f].pts; if (n && fr[f].pts) { k->nl++; k->err += sqrt(pow(m[0] - fr[f].mean[0], 2) + pow(m[1] - fr[f].mean[1], 2) + pow(m[2] - fr[f].mean[2], 2)); } } }
static int cmp(const void *a, const void *b) { double x = *(double *)a, y = *(double *)b; return (x > y) - (x < y); }
static double maxtemp(void) { double m = 0; for (int i = 0; i < 100; i++) { char p[64], t[64] = ""; snprintf(p, 64, "/sys/class/thermal/thermal_zone%d/type", i); FILE *f = fopen(p, "r"); if (!f) continue; if (fscanf(f, "%63s", t) != 1) t[0] = 0; fclose(f); if (!strstr(t, "cpu")) continue; snprintf(p, 64, "/sys/class/thermal/thermal_zone%d/temp", i); int v = 0; if ((f = fopen(p, "r"))) { if (fscanf(f, "%d", &v) != 1) v = 0; fclose(f); } if (v < 150000 && v / 1e3 > m) m = v / 1e3; } return m; }
#define RD(x) do { double t_; if (fscanf(f, "%lf", &t_) != 1) { puts("bad data"); return 1; } x = t_; } while (0)
int main(int ac, char **av) {
  if (ac < 3) return 2; setvbuf(stdout, 0, _IOLBF, 0); double pace = ac > 3 ? atof(av[3]) : 20; FILE *f = fopen(av[1], "r"); if (!f) return 1; long mo[4];
  RD(W); RD(H); for (int i = 0; i < 4; i++) RD(mo[i]); for (int i = 0; i < 16; i++) RD(Q[i]); RD(F); RD(BASE); RD(SIGN); RD(Z0); RD(Z1); RD(TH); RD(SEG); RD(PEAK); RD(AR0); RD(AR1); RD(R0); RD(R1); RD(RMAX); RD(PCMS); RD(NF);
  if (W != MAXW || H != MAXH) return 1; fr = calloc(NF, sizeof *fr); for (int i = 0; i < NF; i++) { Fr *r = fr + i; RD(r->a[0]); RD(r->al[0]); RD(r->a[1]); RD(r->al[1]); RD(r->dots[0]); RD(r->dots[1]); RD(r->laser); RD(r->delta); RD(r->pts); for (int k = 0; k < 3; k++) RD(r->mean[k]); } fclose(f);
  f = fopen(av[2], "rb"); if (!f) return 1; fseek(f, 0, SEEK_END); long sz = ftell(f); rewind(f); bin = malloc(sz); if (fread(bin, 1, sz, f) != (size_t)sz) return 1; fclose(f);
  for (int i = 0; i < 1024; i++) { int x = i & 31, y = i >> 5; wt[i][0] = (32 - x) * (32 - y); wt[i][1] = x * (32 - y); wt[i][2] = (32 - x) * y; wt[i][3] = x * y; }
  int nb = W / BLK; for (int c = 0; c < 2; c++) { size_t n = (size_t)W * H; m1[c] = malloc(4 * n); memcpy(m1[c], bin + mo[2 * c], 4 * n); m2[c] = malloc(2 * n); memcpy(m2[c], bin + mo[2 * c + 1], 2 * n); blkbox[c] = malloc(8 * nb * H);
    for (int y = 0; y < H; y++) for (int b = 0; b < nb; b++) { int x0 = W, x1 = 0, y0 = H, y1 = 0; for (int x = b * BLK; x < (b + 1) * BLK; x++) { int X = m1[c][2 * (y * W + x)], Y = m1[c][2 * (y * W + x) + 1]; if (X < x0) x0 = X; if (X + 1 > x1) x1 = X + 1; if (Y < y0) y0 = Y; if (Y + 1 > y1) y1 = Y + 1; }
      uint16_t *q = blkbox[c] + 4 * (y * nb + b); x0 = x0 < 0 ? 0 : x0; y0 = y0 < 0 ? 0 : y0; x1 = x1 > W - 1 ? W - 1 : x1; y1 = y1 > H - 1 ? H - 1 : y1; if (x0 > x1 || y0 > y1) { q[0] = q[1] = 1; q[2] = q[3] = 0; } else { q[0] = x0 >> TL; q[1] = y0 >> TL; q[2] = x1 >> TL; q[3] = y1 >> TL; } } }
  wk[0] = calloc(1, sizeof(Work)); wk[1] = calloc(1, sizeof(Work)); pthread_t t; pthread_create(&t, 0, thrB, 0);
  printf("%d real frame pairs; PC (python, 1 core) %.1f ms per pair\n", NF, PCMS);
  for (int par = 0; par < 2; par++) { Chk k = {0}; for (int i = 0; i < NF; i++) pair(i, par, &k); memset(&k, 0, sizeof k); for (int c = 0; c < 2; c++) wk[c]->tj = wk[c]->td = wk[c]->tl = 0;
    double t0 = now(); for (int r = 0; r < 3; r++) for (int i = 0; i < NF; i++) pair(i, par, &k); double T = (now() - t0) / (3 * NF); double s = 1e3 / (3 * NF);
    printf("%s: %.2f ms per pair = %.0f pairs/s  (both cameras added up: jpeg %.2f, dots %.2f, laser %.2f)\n", par ? "2 threads (one per camera)" : "1 thread", T * 1e3, 1 / T, (wk[0]->tj + wk[1]->tj) * s, (wk[0]->td + wk[1]->td) * s, (wk[0]->tl + wk[1]->tl) * s);
    printf("   vs PC: points %d vs %d, dot counts same %.1f%%, centre offset mean %.4f mm\n", k.pts, k.ref, 100.0 * k.ok / k.nd, k.err / (k.nl ? k.nl : 1)); }
  int N = pace * 50; if (N > 0) { double *l = malloc(N * sizeof *l); Chk k = {0}; int late = 0; double c0 = maxtemp(), t0 = now(); for (int i = 0; i < N; i++) { double due = t0 + i * .02, n = now(); if (n < due) { struct timespec ts = {0, (long)((due - n) * 1e9)}; nanosleep(&ts, 0); } pair(i % NF, 1, &k); l[i] = (now() - due) * 1e3; late += l[i] > 20; }
    double T = now() - t0; qsort(l, N, sizeof *l, cmp); printf("live pace, 50 pairs/s for %.0f s: %.1f pairs/s done, ready after %.1f ms typical, %.1f ms p95, %.1f ms worst; over 20 ms: %d of %d; hottest cpu sensor %.0f -> %.0f C\n", pace, N / T, l[N / 2], l[(int)(.95 * N)], l[N - 1], late, N, c0, maxtemp()); }
  pthread_mutex_lock(&mu); quit = 1; pthread_cond_broadcast(&cv); pthread_mutex_unlock(&mu); pthread_join(t, 0); return 0; }
