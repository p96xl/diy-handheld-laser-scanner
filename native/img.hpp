// Image step: JPEG (gray only) -> retro dots, or -> rectified laser lines. Same results as dottrack.detect_dots and
// realscan.Stereo.rect + laser_peaks (except the line centre: wider here, see centre()); dark areas are skipped. One Image per camera; not thread safe, use one each.
#pragma once
#include <csetjmp>
#include <cstdio>
#include <cstring>
#include <jpeglib.h>
#include "track.hpp"

namespace img {
using std::vector;
constexpr int W = 1280, H = 800, BLK = 16, TL = 5;                  // rectified in 16 px blocks; 32 px tiles for the brightness map
struct Par { int SEG = 110, PEAK = 160, AREA0 = 8, AREA1 = 800, R0 = 3, R1 = 12, RING_MAX = 3, LASER = 40; };   // names/values: dottrack.py

inline int max16(const uint8_t *p) { uint8_t m = 0; for (int i = 0; i < 16; i++) m = p[i] > m ? p[i] : m; return m; }

class Image {
 public:
  Par par; vector<uint8_t> g; float mean = 0; vector<trk::V2> dots; vector<std::array<float, 2>> peaks;
  Image() : g(W * H), r(W * H), seen(W * H), st(W * H), px(W * H), m1(2 * W * H), m2(W * H), box(4 * (W / BLK) * H) {
    for (int i = 0; i < 1024; i++) { int x = i & 31, y = i >> 5; wt[i][0] = (32 - x) * (32 - y); wt[i][1] = x * (32 - y); wt[i][2] = (32 - x) * y; wt[i][3] = x * y; } }

  // rectification map of camera c, as cv2.initUndistortRectifyMap(..., CV_16SC2)
  void calibrate(const trk::Calib &cal, int c) {
    const trk::Cam &k = cal.cam[c]; const double *P = c ? cal.PB : cal.PA; trk::M3 Rt = trk::tr(c ? cal.R2 : cal.R1);
    for (int v = 0; v < H; v++) for (int u = 0; u < W; u++) {
      trk::V3 d = Rt * trk::V3{(u - P[2]) / P[0], (v - P[6]) / P[5], 1}; double x = d.x / d.z, y = d.y / d.z, r2 = x * x + y * y, q = 1 + ((k.k3 * r2 + k.k2) * r2 + k.k1) * r2;
      double X = k.fx * (x * q + 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x)) + k.cx, Y = k.fy * (y * q + k.p1 * (r2 + 2 * y * y) + 2 * k.p2 * x * y) + k.cy;
      int iu = (int)std::lrint(std::clamp(X * 32, -1e6, 1e6)), iv = (int)std::lrint(std::clamp(Y * 32, -1e6, 1e6)), i = v * W + u; m1[2 * i] = iu >> 5; m1[2 * i + 1] = iv >> 5; m2[i] = (iv & 31) * 32 + (iu & 31); }
    int nb = W / BLK; for (int y = 0; y < H; y++) for (int b = 0; b < nb; b++) { int x0 = W, x1 = -1, y0 = H, y1 = -1; for (int x = b * BLK; x < (b + 1) * BLK; x++) { int X = m1[2 * (y * W + x)], Y = m1[2 * (y * W + x) + 1]; x0 = std::min(x0, X); x1 = std::max(x1, X + 1); y0 = std::min(y0, Y); y1 = std::max(y1, Y + 1); }
      uint16_t *q = &box[4 * (y * nb + b)]; x0 = std::max(x0, 0); y0 = std::max(y0, 0); x1 = std::min(x1, W - 1); y1 = std::min(y1, H - 1); if (x0 > x1 || y0 > y1) { q[0] = q[1] = 1; q[2] = q[3] = 0; } else { q[0] = x0 >> TL; q[1] = y0 >> TL; q[2] = x1 >> TL; q[3] = y1 >> TL; } } }

  // false: broken or wrong-size JPEG (happens after USB hiccups), frame to be skipped
  bool decode(const uint8_t *p, size_t n) {
    struct Err { jpeg_error_mgr m; jmp_buf j; } e; jpeg_decompress_struct c; c.err = jpeg_std_error(&e.m);
    e.m.error_exit = [](j_common_ptr c) { longjmp(((Err *)c->err)->j, 1); }; e.m.output_message = [](j_common_ptr) {};
    if (setjmp(e.j)) { jpeg_destroy_decompress(&c); return false; }
    jpeg_create_decompress(&c); jpeg_mem_src(&c, p, n); jpeg_read_header(&c, TRUE); if (c.image_width != (unsigned)W || c.image_height != (unsigned)H) { jpeg_destroy_decompress(&c); return false; }
    c.out_color_space = JCS_GRAYSCALE; jpeg_start_decompress(&c);
    while (c.output_scanline < (unsigned)H) { JSAMPROW q[8]; for (int i = 0; i < 8; i++) q[i] = &g[(size_t)W * std::min<int>(c.output_scanline + i, H - 1)]; jpeg_read_scanlines(&c, q, 8); }
    bool ok = e.m.num_warnings == 0; jpeg_finish_decompress(&c); jpeg_destroy_decompress(&c); if (!ok) return false;
    long s = 0; for (int y = 0; y < H; y += 4) for (int x = 0; x < W; x += 4) s += g[y * W + x]; mean = s / float((W / 4) * (H / 4)); return true; }

  void find_dots() {
    dots.clear(); peaks.clear(); int nt = 0; const int S = par.SEG;
    for (int y = 0; y < H; y++) for (int bx = 0; bx < W; bx += 16) { if (max16(&g[y * W + bx]) <= S) continue; for (int x = bx; x < bx + 16; x++) { int i = y * W + x; if (g[i] > S && !seen[i]) blob(i, nt); } }
    for (int k = 0; k < nt; k++) seen[px[k]] = 0; }

  void find_laser() {
    peaks.clear(); const int tw = W >> TL, nb = W / BLK, TH = par.LASER; std::memset(tile, 0, sizeof tile);
    for (int y = 0; y < H; y++) { uint8_t *t = tile + (y >> TL) * tw; for (int x = 0; x < W; x += 16) t[x >> TL] = std::max<int>(t[x >> TL], max16(&g[y * W + x])); }
    for (int y = 0; y < H; y++) { uint8_t need[W / BLK + 2] = {}; bool any = false;          // need[b + 1]: block b or a neighbour has light in its source area
      for (int b = 0; b < nb; b++) { const uint16_t *q = &box[4 * (y * nb + b)]; bool hit = false; for (int ty = q[1]; ty <= q[3] && !hit; ty++) for (int tx = q[0]; tx <= q[2]; tx++) hit |= tile[ty * tw + tx] >= TH; if (hit) need[b] = need[b + 1] = need[b + 2] = 1, any = true; }
      if (any && rectify_row(y, need) >= TH) row_peaks(y); } }

 // Laser check: for every peak find_laser found, the line's width at half its height (FWHM, px, on the rectified row,
  // sub-pixel), its peak brightness above the background, and whether it clips (>= 250: a clipped line looks wider and
  // flat-topped, and its centre is found less precisely).
  void laser_widths(vector<float> &w, vector<int> &pk, int &clipped) const {
    w.clear(); pk.clear(); clipped = 0;
    for (auto &p : peaks) { int y = (int)p[1], x0 = (int)std::lround(p[0]); if (x0 < 30 || x0 >= W - 30) continue; const uint8_t *q = &r[y * W];
      int c = x0; for (int k = -3; k <= 3; k++) if (q[x0 + k] > q[c]) c = x0 + k; int top = q[c];
      int bg = 255; for (int k = 15; k <= 28; k++) bg = std::min<int>(bg, std::min(q[c - k], q[c + k]));
      if (top - bg < 25) continue; double half = bg + (top - bg) / 2.0; int a = c, b = c;
      while (a > c - 14 && q[a - 1] >= half) a--; while (b < c + 14 && q[b + 1] >= half) b++; if (a <= c - 14 || b >= c + 14) continue;      // no clear edges: not a clean line here
      double la = a - (q[a] - half) / std::max(1.0, (double)q[a] - q[a - 1]), rb = b + (q[b] - half) / std::max(1.0, (double)q[b] - q[b + 1]);
      w.push_back((float)(rb - la)); pk.push_back(top - bg); clipped += top >= 250; } }
 private:
  vector<uint8_t> r, seen; vector<int> st, px; vector<int16_t> m1; vector<uint16_t> m2, box; int32_t wt[1024][4]; uint8_t tile[(W >> TL) * ((H >> TL) + 1)];
  int at(int x, int y) const { return x >= 0 && y >= 0 && x < W && y < H ? g[y * W + x] : 0; }

  void blob(int i, int &nt) {                                     // flood fill, then the dot tests (size, shape, brightness, dark ring)
    const int S = par.SEG, R0 = par.R0, R1 = par.R1; int sp = 0, x0 = W, x1 = 0, y0 = H, y1 = 0, mx = 0, s = nt; st[sp++] = i; seen[i] = 1;
    while (sp) { int p = st[--sp], X = p % W, Y = p / W; px[nt++] = p; x0 = std::min(x0, X); x1 = std::max(x1, X); y0 = std::min(y0, Y); y1 = std::max(y1, Y); mx = std::max<int>(mx, g[p]);
      for (int b = std::max(Y - 1, 0); b <= std::min(Y + 1, H - 1); b++) for (int a = std::max(X - 1, 0); a <= std::min(X + 1, W - 1); a++) { int q = b * W + a; if (!seen[q] && g[q] > S) { seen[q] = 1; st[sp++] = q; } } }
    int bw = x1 - x0 + 1, bh = y1 - y0 + 1, ar = nt - s; double as = (double)bw / bh; if (ar < par.AREA0 || ar > par.AREA1 || (double)ar / (bw * bh) < .45 || !(as > .33 && as < 3) || mx < par.PEAK) return;
    if (x0 < R1 || y0 < R1 || x0 + bw + R1 > W || y0 + bh + R1 > H) return;
    int ww = bw + 2 * R1, hh = bh + 2 * R1; inn.assign((size_t)ww * hh, 0); double sx = 0, sy = 0, sw = 0;
    for (int k = s; k < nt; k++) { int X = px[k] % W, Y = px[k] / W, v = g[px[k]] - S; sx += (double)v * X; sy += (double)v * Y; sw += v; int cx = X - x0 + R1, cy = Y - y0 + R1; for (int b = cy - R0; b <= cy + R0; b++) std::memset(&inn[b * ww + cx - R0], 1, 2 * R0 + 1); }
    int bad = 0; for (int b = 0; b < hh; b++) for (int a = 0; a < ww; a++) bad += !inn[b * ww + a] && g[(y0 - R1 + b) * W + x0 - R1 + a] > S; if (bad <= par.RING_MAX) dots.push_back({sx / sw, sy / sw}); }
  vector<uint8_t> inn;

  int rectify_row(int y, const uint8_t *need) {
    uint8_t *o = &r[y * W]; std::memset(o, 0, W); const int16_t *a = &m1[2 * y * W]; const uint16_t *f = &m2[y * W]; int mx = 0;
    for (int b = 0; b < W / BLK; b++) if (need[b + 1]) for (int x = b * BLK; x < (b + 1) * BLK; x++) { int X = a[2 * x], Y = a[2 * x + 1], v; const int32_t *k = wt[f[x] & 1023];
      if (X >= 0 && Y >= 0 && X < W - 1 && Y < H - 1) { const uint8_t *p = &g[Y * W + X]; v = p[0] * k[0] + p[1] * k[1] + p[W] * k[2] + p[W + 1] * k[3]; } else v = at(X, Y) * k[0] + at(X + 1, Y) * k[1] + at(X, Y + 1) * k[2] + at(X + 1, Y + 1) * k[3];
      o[x] = (v + 512) >> 10; mx = std::max<int>(mx, o[x]); }
    return mx; }

  // Sub-pixel centre of the line around the (blurred) local maximum x: brightness-weighted centre over the whole peak, out to
  // the dark valley on each side (at most 8 px: a 17 px window). A wide window averages out pixel and JPEG noise and speckle;
  // stopping at the valleys keeps a second line (fast mode) or a neighbouring edge out. Tested on recorded scans: noise within
  // a line 0.215 -> 0.136 mm on glossy white Lego, 0.172 -> 0.13 mm on the bracket, surface not moved (< 0.03 mm), same size.
  // Using only the brightest 3 px (to dodge the glow in white plastic) was worse: 0.33 mm.
  static float centre(const uint8_t *z, int x) {
    const int KM = 8; int lo = 0, hi = 0;
    while (lo < KM && x - lo - 1 >= 0 && z[x - lo - 1] <= z[x - lo]) lo++;
    while (hi < KM && x + hi + 1 < W && z[x + hi + 1] <= z[x + hi]) hi++;
    int mn = std::max(z[x - lo], z[x + hi]); double s = 0, m = 0; for (int k = -lo; k <= hi; k++) { int t = z[x + k] - mn; if (t > 0) { s += t; m += t * k; } }
    return x + m / std::max(s, 1e-6); }
  void row_peaks(int y) {                                         // 5-tap blur, local maxima over 9 px, centre out to the valleys (centre()), one per 12 px
    const uint8_t *q = &r[y * W]; uint8_t buf[W + 16] = {}, *z = buf + 8; const int TH = par.LASER; auto R = [&](int x) { return (int)q[x < 0 ? -x : x >= W ? 2 * W - 2 - x : x]; };
    for (int x = 2; x < W - 2; x++) z[x] = (q[x - 2] + 4 * q[x - 1] + 6 * q[x] + 4 * q[x + 1] + q[x + 2] + 8) >> 4; for (int x : {0, 1, W - 2, W - 1}) z[x] = (R(x - 2) + 4 * R(x - 1) + 6 * R(x) + 4 * R(x + 1) + R(x + 2) + 8) >> 4;
    float p[256]; int v[256], n = 0;
    for (int bx = 0; bx < W; bx += 16) { if (max16(z + bx) < TH) continue; for (int x = std::max(bx, 2); x < std::min(bx + 16, W - 2) && n < 256; x++) { int c = z[x]; if (c < TH) continue; bool top = true; for (int k = -4; k <= 4; k++) top &= z[x + k] <= c; if (!top) continue;
      p[n] = centre(z, x); v[n++] = c; } }
    bool close[256]; for (int i = 0; i < n; i++) close[i] = i + 1 < n && p[i + 1] - p[i] < 12;
    for (int i = 0; i < n; i++) { if (!close[i]) { peaks.push_back({p[i], (float)y}); continue; } if (v[i + 1] <= v[i]) { p[i + 1] = p[i]; v[i + 1] = v[i]; } } }
};
}  // namespace img
