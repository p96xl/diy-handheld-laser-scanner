// Native port of tools/dottrack.py's Scanner (+ tools/dotba.py): dots of each frame -> rig pose, dot map, laser cloud.
// No dependencies. Same steps, gates and thresholds as the Python; what differs on purpose:
//  * pose fit:   Gauss-Newton with exact derivatives instead of scipy's numeric ones (same Huber cost)
//  * cleanup:    bundle adjustment solves the poses out block by block (Schur complement), so it's a small dense
//                system of 3 x dots however long the scan is
//  * Opt.undist_iters / fold_guard: optional accuracy fixes, see there
#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <random>
#ifdef __linux__
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846   // not defined by Windows' math headers
#endif

#ifndef SCANNER_KEYHASH
#define SCANNER_KEYHASH
// packed-coordinate keys: mix the bits (an identity hash with power-of-two buckets would use only x)
struct KeyHash { size_t operator()(uint64_t k) const { k ^= k >> 33; k *= 0xff51afd7ed558ccdULL; k ^= k >> 33; k *= 0xc4ceb9fe1a85ec53ULL; k ^= k >> 33; return (size_t)k; } };
#endif
namespace trk {
using std::vector;
inline double now_ms() { using namespace std::chrono; return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count(); }

struct V2 { double x = 0, y = 0; };
struct V3 { double x = 0, y = 0, z = 0; double &operator[](int i) { return (&x)[i]; } double operator[](int i) const { return (&x)[i]; } };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double norm(V3 a) { return std::sqrt(dot(a, a)); }
struct M3 { double m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}; double *operator[](int r) { return m + 3 * r; } const double *operator[](int r) const { return m + 3 * r; } };
inline M3 operator*(const M3 &a, const M3 &b) { M3 c; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]; return c; }
inline V3 operator*(const M3 &a, V3 v) { return {a[0][0] * v.x + a[0][1] * v.y + a[0][2] * v.z, a[1][0] * v.x + a[1][1] * v.y + a[1][2] * v.z, a[2][0] * v.x + a[2][1] * v.y + a[2][2] * v.z}; }
inline M3 tr(const M3 &a) { M3 c; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) c[i][j] = a[j][i]; return c; }
struct T4 { M3 R; V3 t; };                                   // x -> R x + t
inline V3 operator*(const T4 &T, V3 v) { return T.R * v + T.t; }
inline T4 operator*(const T4 &a, const T4 &b) { return {a.R * b.R, a.R * b.t + a.t}; }
inline T4 inv(const T4 &a) { M3 r = tr(a.R); return {r, (r * a.t) * -1.0}; }
inline M3 expm(V3 w) {
  double a = norm(w), A = a < 1e-8 ? 1 - a * a / 6 : std::sin(a) / a, B = a < 1e-4 ? .5 - a * a / 24 : (1 - std::cos(a)) / (a * a);
  M3 K; double k[9] = {0, -w.z, w.y, w.z, 0, -w.x, -w.y, w.x, 0}; std::copy(k, k + 9, K.m);
  M3 K2 = K * K, R; for (int i = 0; i < 9; i++) R.m[i] = (i % 4 == 0) + A * K.m[i] + B * K2.m[i]; return R; }
inline double angle(const M3 &R) { return std::acos(std::clamp((R[0][0] + R[1][1] + R[2][2] - 1) / 2, -1.0, 1.0)); }
inline V3 logm(const M3 &R) { V3 v{R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]}; double a = angle(R); return v * (a < 1e-6 ? .5 : a / (2 * std::sin(a))); }   // tracking steps are far below 180 deg
inline T4 step(const T4 &T, const double *p) { return T * T4{expm({p[0], p[1], p[2]}), {p[3], p[4], p[5]}}; }
inline T4 interp(const T4 &a, const T4 &b, double f) { T4 r = inv(a) * b; return a * T4{expm(logm(r.R) * f), r.t * f}; }

// symmetric Jacobi eigen decomposition, eigenvalues in w (unsorted), vectors in the columns of v
template <int N> void jacobi(double (&a)[N][N], double (&w)[N], double (&v)[N][N]) {
  for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) v[i][j] = i == j;
  for (int it = 0; it < 60; it++) { double off = 0, dg = 0; for (int i = 0; i < N; i++) { dg += a[i][i] * a[i][i]; for (int j = i + 1; j < N; j++) off += a[i][j] * a[i][j]; }
    if (off <= 1e-28 * dg || off == 0) break;
    for (int p = 0; p < N; p++) for (int q = p + 1; q < N; q++) { if (a[p][q] == 0) continue;
      double th = (a[q][q] - a[p][p]) / (2 * a[p][q]), t = (th >= 0 ? 1 : -1) / (std::fabs(th) + std::sqrt(th * th + 1)), c = 1 / std::sqrt(t * t + 1), s = t * c;
      for (int k = 0; k < N; k++) { double x = a[k][p], y = a[k][q]; a[k][p] = c * x - s * y; a[k][q] = s * x + c * y; }
      for (int k = 0; k < N; k++) { double x = a[p][k], y = a[q][k]; a[p][k] = c * x - s * y; a[q][k] = s * x + c * y; }
      for (int k = 0; k < N; k++) { double x = v[k][p], y = v[k][q]; v[k][p] = c * x - s * y; v[k][q] = s * x + c * y; } } }
  for (int i = 0; i < N; i++) w[i] = a[i][i]; }

inline T4 kabsch(const vector<V3> &A, const vector<V3> &B) {        // R A + t ~ B, Horn's quaternion form
  V3 ca, cb; int n = A.size(); for (int i = 0; i < n; i++) { ca = ca + A[i]; cb = cb + B[i]; } ca = ca * (1. / n); cb = cb * (1. / n);
  double S[3][3] = {}; for (int i = 0; i < n; i++) { V3 a = A[i] - ca, b = B[i] - cb; for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) S[r][c] += a[r] * b[c]; }
  double N[4][4] = {{S[0][0] + S[1][1] + S[2][2], S[1][2] - S[2][1], S[2][0] - S[0][2], S[0][1] - S[1][0]},
                    {0, S[0][0] - S[1][1] - S[2][2], S[0][1] + S[1][0], S[2][0] + S[0][2]}, {0, 0, -S[0][0] + S[1][1] - S[2][2], S[1][2] + S[2][1]}, {0, 0, 0, -S[0][0] - S[1][1] + S[2][2]}};
  for (int i = 0; i < 4; i++) for (int j = 0; j < i; j++) N[i][j] = N[j][i];
  double w[4], v[4][4]; jacobi<4>(N, w, v); int k = std::max_element(w, w + 4) - w; double q0 = v[0][k], x = v[1][k], y = v[2][k], z = v[3][k];
  M3 R; double r[9] = {q0 * q0 + x * x - y * y - z * z, 2 * (x * y - q0 * z), 2 * (x * z + q0 * y), 2 * (x * y + q0 * z), q0 * q0 - x * x + y * y - z * z, 2 * (y * z - q0 * x), 2 * (x * z - q0 * y), 2 * (y * z + q0 * x), q0 * q0 - x * x - y * y + z * z};
  std::copy(r, r + 9, R.m); return {R, cb - R * ca}; }

// Which cores to run on. Phones mix slow power-saving cores with fast ones (Nothing Phone 2: 4 x 1.8 GHz, 3 x 2.5, 1 x 3.0 GHz) and the
// same image takes 8 ms on a slow core, 2 on a fast one, 1.4 on the fastest: the busy threads are pinned to the fast cores.
struct Cores { vector<int> all, fast, top, fast_not_top; };       // top: the fastest core(s); everything empty if the system doesn't say
inline const Cores &cores() {
  static const Cores c = [] { Cores c; vector<long> f; for (int i = 0; i < 64; i++) { char p[96]; snprintf(p, sizeof p, "/sys/devices/system/cpu/cpu%d/cpufreq/cpuinfo_max_freq", i); FILE *h = fopen(p, "r"); long v = 0; if (!h) { if (i >= 8) break; continue; } if (fscanf(h, "%ld", &v) != 1) v = 0; fclose(h); if (v > 0) { c.all.push_back(i); f.push_back(v); } }
    if (c.all.empty()) return c; long mx = *std::max_element(f.begin(), f.end()); for (size_t k = 0; k < f.size(); k++) { if (f[k] >= mx * 3 / 4) c.fast.push_back(c.all[k]); if (f[k] == mx) c.top.push_back(c.all[k]); }
    for (int x : c.fast) if (c.top.size() == c.fast.size() || std::find(c.top.begin(), c.top.end(), x) == c.top.end()) c.fast_not_top.push_back(x); return c; }();
  return c; }
inline void pin(const vector<int> &cpus, int nice = 0) {           // this thread onto these cores (no-op if unknown); nice < 0 needs root, ignored otherwise
#ifdef __linux__
  if (!cpus.empty()) { cpu_set_t s; CPU_ZERO(&s); for (int x : cpus) CPU_SET(x, &s); sched_setaffinity(0, sizeof s, &s); } if (nice) setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), nice);
#else
  (void)cpus; (void)nice;                                           // other systems: leave it to the scheduler
#endif
}

// fn(i, thread) for i in [0, n): nth threads take chunks off a shared counter (fast and slow cores both stay busy)
template <class F> void par_for(int n, int nth, int chunk, F fn) {
  if (nth <= 1 || n <= chunk) { for (int i = 0; i < n; i++) fn(i, 0); return; }
  std::atomic<int> next{0}; auto w = [&](int t) { for (;;) { int a = next.fetch_add(chunk); if (a >= n) return; for (int i = a, e = std::min(n, a + chunk); i < e; i++) fn(i, t); } };
  vector<std::thread> th; for (int t = 1; t < nth; t++) th.emplace_back([&w, t] { pin(cores().fast); w(t); }); w(0); for (auto &x : th) x.join(); }
inline double dotn(const double *a, const double *b, int n) {
#pragma clang fp reassociate(on)
  double s = 0; for (int k = 0; k < n; k++) s += a[k] * b[k]; return s; }       // reassociate: the compiler may sum in SIMD lanes
// in-place Cholesky solve of the symmetric positive system A x = b (row-major n x n, lower triangle used); false if not positive.
// Blocks of 48 columns: the diagonal block on this thread, then the rows below it shared out over nth threads.
inline bool chol(vector<double> &A, vector<double> &b, int n, int nth = 1) {
  const int B = 48;
  for (int J0 = 0; J0 < n; J0 += B) { int J1 = std::min(n, J0 + B);
    for (int j = J0; j < J1; j++) { double *Aj = &A[(size_t)j * n]; double d = Aj[j] - dotn(Aj, Aj, j); if (!(d > 0)) return false; d = Aj[j] = std::sqrt(d);
      for (int i = j + 1; i < J1; i++) { double *Ai = &A[(size_t)i * n]; Ai[j] = (Ai[j] - dotn(Ai, Aj, j)) / d; } }
    par_for(n - J1, nth, 16, [&](int r, int) { double *Ai = &A[(size_t)(J1 + r) * n]; for (int j = J0; j < J1; j++) { const double *Aj = &A[(size_t)j * n]; Ai[j] = (Ai[j] - dotn(Ai, Aj, j)) / Aj[j]; } }); }
  for (int i = 0; i < n; i++) b[i] = (b[i] - dotn(&A[(size_t)i * n], b.data(), i)) / A[(size_t)i * n + i];
  for (int i = n; i-- > 0;) { double s = b[i]; for (int k = i + 1; k < n; k++) s -= A[(size_t)k * n + i] * b[k]; b[i] = s / A[(size_t)i * n + i]; }
  return true; }
inline bool inv6(const double *A, double *I) {                     // 6x6 symmetric positive -> inverse
  double L[36] = {}; for (int j = 0; j < 6; j++) { double d = A[7 * j]; for (int k = 0; k < j; k++) d -= L[6 * j + k] * L[6 * j + k]; if (!(d > 0)) return false; L[7 * j] = std::sqrt(d); for (int i = j + 1; i < 6; i++) { double s = A[6 * i + j]; for (int k = 0; k < j; k++) s -= L[6 * i + k] * L[6 * j + k]; L[6 * i + j] = s / L[7 * j]; } }
  for (int c = 0; c < 6; c++) { double y[6]; for (int i = 0; i < 6; i++) { double s = i == c; for (int k = 0; k < i; k++) s -= L[6 * i + k] * y[k]; y[i] = s / L[7 * i]; } for (int i = 5; i >= 0; i--) { double s = y[i]; for (int k = i + 1; k < 6; k++) s -= L[6 * k + i] * y[k]; y[i] = s / L[7 * i]; } for (int i = 0; i < 6; i++) I[6 * i + c] = y[i]; }
  return true; }

struct Opt {                                     // names and values as in dottrack.py
  double DOT_DY = 2.5, Z0 = 200, Z1 = 900, NN_GATE = 6, FIT_TOL = 2, MAP_TOL = 3, MAX_PX = 1.5, RAY_GAP = .8, RAY_ANGLE = 3, SEARCH_PX = 120;
  int CONFIRM_N = 3, CONFIRM_2D = 5, MIN_DOTS = 4, MIN_OBS = 5, MIN_OBS_DOTS = 3, INIT_DOTS = 3, RAY_KEEP = 120, INTERP_MAX_GAP = 4;
  double TILT_GAIN = .5, TILT_MAX = 1.5 * M_PI / 180, JUMP_MM = 12, JUMP_DEG = 4, PLANE_TOL = 1, PLANE_MIN_ANGLE = 15, MERGE_MM = 12;
  int PLANE_FIT_PTS = 40000, OPT_EVERY = 150, OPT_KF = 5, OPT_NFEV = 15;
  int FINAL_THREADS = 4;                         // the final cleanup (nothing else running then) on this many cores; cleanups while scanning use one
  double DOT_TRIM = 0;                            // (no gain on real scans so far: dots are already ~0.3 px) final cleanup: drop dot sightings > this x the median error between the two rounds (0 = off)
  int REFINE_ROUNDS = 2; double REFINE_NOISE = .35, REFINE_ROT_DEG = .3, REFINE_SHIFT_MM = .6;   // after the scan: nudge each laser line onto the surface the others agree on (0 rounds = off); prior widths
  int SUPPORT_FRAMES = 3; double SUPPORT_MM = 2;   // final cloud: a point needs this many different frames hitting its cell (1 = keep all)
  double GRAZE_DEG = 25;                         // laser points on surfaces seen nearly edge-on (line within this of the view ray) are dropped: the hairy streaks. 0 = keep
  double FINAL_RTOL = 1e-5;                      // final cleanup stops when a step gains less than this share of the cost: on the 2026-12-21 bracket scan
                                                 // every pose within .033 mm of running all 40 steps, 3x faster (1e-4: one pose .5 mm off)
  double WEAK_MM = 0;                            // frames whose dots pin the pose down worse than this (pose_sigma) don't take part in a
                                                 // cleanup, they follow their neighbours: with ~3 dots it could swing them (and all after) by cm. 0 = off
  double PRIOR_MM = 5;                           // cleanup: each pose is held to where the tracker had it with this slack (mm at 400 mm; dot noise
                                                 // .3 px). Frames with good dots are ~20x better known than this and move freely; a stretch
                                                 // tied to the rest by a few dots no longer drifts off by cm. 0 = off
  int RELOCK_GAP = 2;                            // lost for more frames than this: the next pose must be proven (see relock_ok). 0 = off
  bool PROVE_3D = true;                          // poses from the 3D search always need that proof
  int RELOCK_DOTS = 4; double RELOCK_PX = .8, RELOCK_SHARE = .7, RELOCK_SIGMA = 1;
  bool PREDICT_FIRST = true;                     // match at the predicted pose first; search for a shift only if that explains < TRUST of the dots
  double TRUST = .8, DROP_MM = 2;                // DROP_MM: after the final cleanup, leave out frames that don't agree with the map (pose_sigma). 0 = keep
  bool ba = true;
  bool interleave = true;                        // false: old recordings, rings + lasers on every frame (tracking only, no laser here)
  bool async = false;                            // cleanups while scanning run on their own thread (live use)
  int lag = 0;                                   // test aid: take a cleanup over exactly this many frames after its start (repeatable)
  int undist_iters = 5;                          // 5 = what OpenCV does by default; more = exact near the image edges
  bool fold_guard = false;                       // ignore map dots so far outside the view that the lens model folds them back in
};

struct Cam { double fx, fy, cx, cy, k1, k2, p1, p2, k3; M3 R; V3 t; double r2max; };     // R, t: rig (rectified A) -> camera

struct Calib {
  Cam cam[2]; M3 R1, R2, Rab; V3 Tab; double PA[12], PB[12], Q[16], f, base, sign;
  bool load(const char *path) {
    FILE *h = fopen(path, "r"); if (!h) return false; vector<double> v; double x; while (fscanf(h, "%lf", &x) == 1) v.push_back(x); fclose(h); if (v.size() != 101) return false;
    const double *p = v.data(); auto m3 = [&](M3 &m) { std::copy(p, p + 9, m.m); p += 9; };
    for (int c = 0; c < 2; c++) { M3 K; m3(K); cam[c].fx = K[0][0]; cam[c].fy = K[1][1]; cam[c].cx = K[0][2]; cam[c].cy = K[1][2]; cam[c].k1 = p[0]; cam[c].k2 = p[1]; cam[c].p1 = p[2]; cam[c].p2 = p[3]; cam[c].k3 = p[4]; p += 5; }
    m3(R1); m3(R2); std::copy(p, p + 12, PA); p += 12; std::copy(p, p + 12, PB); p += 12; std::copy(p, p + 16, Q); p += 16; m3(Rab); Tab = {p[0], p[1], p[2]}; p += 3; f = p[0]; base = p[1]; sign = p[2];
    cam[0].R = tr(R1); cam[0].t = {};
    for (auto &c : cam) { c.r2max = 1e9; for (double r = 0; r < 3; r += .001) { double r2 = r * r; if (1 + 3 * c.k1 * r2 + 5 * c.k2 * r2 * r2 + 7 * c.k3 * r2 * r2 * r2 <= 0) { c.r2max = r2; break; } } }
    set_tilt(0); return true; }
  M3 tiltM(double d) const { M3 Rx; Rx[1][1] = Rx[2][2] = std::cos(d); Rx[1][2] = -std::sin(d); Rx[2][1] = std::sin(d); return tr(R2) * Rx * R2; }
  Cam tilted(double d) const { Cam c = cam[1]; M3 M = tiltM(d); c.R = M * Rab * tr(R1); c.t = M * Tab; return c; }
  void set_tilt(double d) { cam[1] = tilted(d); }                                       // camera B as currently tilted
  V2 undist(int c, V2 p, int iters) const {
    const Cam &k = cam[c]; double x0 = (p.x - k.cx) / k.fx, y0 = (p.y - k.cy) / k.fy, x = x0, y = y0;
    for (int i = 0; i < iters; i++) { double r2 = x * x + y * y, ic = 1 / (1 + ((k.k3 * r2 + k.k2) * r2 + k.k1) * r2); if (ic < 0) { x = x0; y = y0; break; }
      double dx = 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x), dy = k.p1 * (r2 + 2 * y * y) + 2 * k.p2 * x * y; x = (x0 - dx) * ic; y = (y0 - dy) * ic; }
    return {x, y}; }
  V2 rectify(int c, V2 px, double delta, int iters) const {                              // raw pixel -> rectified pixel
    V2 u = undist(c, px, iters); V3 d = {u.x, u.y, 1}; const double *P = c ? PB : PA;
    if (c && delta) d = tiltM(-delta) * d;                                                // undo the tilt
    d = (c ? R2 : R1) * d; double w = P[8] * d.x + P[9] * d.y + P[10] * d.z; return {(P[0] * d.x + P[1] * d.y + P[2] * d.z) / w, (P[4] * d.x + P[5] * d.y + P[6] * d.z) / w}; }
  V3 to3d(double x, double y, double d) const { double q[4]; for (int i = 0; i < 4; i++) q[i] = Q[4 * i] * x + Q[4 * i + 1] * y + Q[4 * i + 2] * d + Q[4 * i + 3]; return {q[0] / q[3], q[1] / q[3], q[2] / q[3]}; }
};

// rig-frame point -> pixel; J (optional) = d pixel / d rig point, 2x3. false when behind the camera.
inline bool project(const Cam &c, V3 X, V2 &px, double *J = nullptr, bool guard = false) {
  V3 p = c.R * X + c.t; if (p.z <= 1) return false; double iz = 1 / p.z, x = p.x * iz, y = p.y * iz, r2 = x * x + y * y; if (guard && r2 > c.r2max) return false;
  double g = 1 + ((c.k3 * r2 + c.k2) * r2 + c.k1) * r2;
  px.x = c.fx * (x * g + 2 * c.p1 * x * y + c.p2 * (r2 + 2 * x * x)) + c.cx; px.y = c.fy * (y * g + c.p1 * (r2 + 2 * y * y) + 2 * c.p2 * x * y) + c.cy;
  if (J) { double dg = c.k1 + (2 * c.k2 + 3 * c.k3 * r2) * r2, a = c.fx * (g + 2 * x * x * dg + 2 * c.p1 * y + 6 * c.p2 * x), b = c.fx * (2 * x * y * dg + 2 * c.p1 * x + 2 * c.p2 * y),
           d = c.fy * (2 * x * y * dg + 2 * c.p1 * x + 2 * c.p2 * y), e = c.fy * (g + 2 * y * y * dg + 6 * c.p1 * y + 2 * c.p2 * x);
    double u[3] = {a * iz, b * iz, -(a * x + b * y) * iz}, v[3] = {d * iz, e * iz, -(d * x + e * y) * iz};
    for (int k = 0; k < 3; k++) { J[k] = u[0] * c.R[0][k] + u[1] * c.R[1][k] + u[2] * c.R[2][k]; J[3 + k] = v[0] * c.R[0][k] + v[1] * c.R[1][k] + v[2] * c.R[2][k]; } }
  return true; }
inline double hub(double r) { double a = std::fabs(r); return a <= 1 ? r * r : 2 * a - 1; }          // scipy's huber, f_scale 1 px
inline double hubw(double r) { double a = std::fabs(r); return a <= 1 ? 1 : 1 / a; }

using Pts = std::shared_ptr<const vector<V3>>;                     // one frame's laser points (rig frame); shared with the display
inline Pts pts(vector<V3> v) { return std::make_shared<const vector<V3>>(std::move(v)); }
struct Obs { uint8_t cam; int dot; V2 xy; };
struct Rec { T4 T; double delta = 0; vector<Obs> obs; Pts L; bool interp = false; int f0 = 0, f1 = 0; double a = 0; };
struct Plane { V3 n; double c; };
struct Frame { float mean; vector<V2> dots[2]; vector<std::array<float, 2>> peaks[2]; };            // peaks: x, row
struct Info { bool dots = false, ok = false; int match = 0, n3d = 0, laser = 0; double rms = NAN; const char *how = ""; bool jump = false; };

struct Tracker {
  Calib cal; Opt o;
  // map
  vector<V3> pos; vector<int> n, seen; vector<uint8_t> alive;
  // state
  T4 T, Tprev; bool hasT = false, hasPrev = false; int fprev = 0, last_ok = 0, nf = 0, n_ok = 0, n_dotf = 0, n_jumps = 0, n_drop = 0, last_opt = 0, n_unproven = 0;
  double delta = 0; bool last_dots = false, has_ml = false; double ml = 0; int prev_dot_ok = -1;
  struct Ray { V3 o, d; int f; uint8_t cam; V2 xy; }; vector<Ray> rays;
  std::map<int, Rec> rec; vector<std::pair<int, vector<V3>>> pending; vector<Plane> planes; size_t plane_buf = 0; long kept[2] = {0, 0};
  struct Match { uint8_t cam; int dot, oi; }; vector<Match> last_m;
  vector<int> placed;                            // laser frames placed since the caller last cleared this
  int epoch = 0;                                 // +1 whenever poses already handed out changed (redraw)
  int map_ver = 0;                               // +1 whenever the dot map changes (the 3D search keeps its tables while it doesn't)
  struct Search { struct P2 { double l; int a, b; }; int ver = -1, M = -1; vector<double> D; vector<P2> pr; vector<std::pair<float, int>> nb; } sc;
  vector<double> t_pose, t_laser, t_ba; double t_final = 0; std::mt19937 rng{0};

  bool conf(int i) const { return alive[i] && (n[i] >= o.CONFIRM_N || seen[i] >= o.CONFIRM_2D); }
  int n_conf() const { int c = 0; for (size_t i = 0; i < pos.size(); i++) c += conf(i); return c; }
  int n_alive() const { int c = 0; for (auto a : alive) c += a; return c; }
  int add(V3 x) { map_ver++; pos.push_back(x); n.push_back(1); seen.push_back(0); alive.push_back(1); return pos.size() - 1; }
  int nearest(V3 x, double &d) const { int b = -1; double bd = 1e300; for (size_t i = 0; i < pos.size(); i++) if (alive[i]) { V3 e = pos[i] - x; double q = dot(e, e); if (q < bd) { bd = q; b = i; } } d = std::sqrt(bd); return b; }
  vector<int> map_update(const vector<V3> &X) {
    map_ver++; vector<int> ids; int n0 = pos.size(); vector<std::pair<int, double>> nn; for (auto &x : X) { double d; int j = n0 ? nearest(x, d) : -1; nn.push_back({j, j < 0 ? 1e300 : d}); }
    std::set<int> used; for (size_t i = 0; i < X.size(); i++) { int j = nn[i].first; if (nn[i].second < o.MAP_TOL && !used.count(j)) { pos[j] = (pos[j] * n[j] + X[i]) * (1. / (n[j] + 1)); n[j]++; used.insert(j); ids.push_back(j); } else ids.push_back(add(X[i])); }
    return ids; }

  void update_tilt(const vector<V2> &a, const vector<V2> &b) {
    if (a.size() < 2 || b.size() < 2) return; vector<V2> ra, rb; for (auto p : a) ra.push_back(cal.rectify(0, p, 0, o.undist_iters)); for (auto p : b) rb.push_back(cal.rectify(1, p, delta, o.undist_iters));
    vector<double> c; double lo = cal.f * cal.base / o.Z1, hi = cal.f * cal.base / o.Z0; for (auto p : ra) for (auto q : rb) { double dy = q.y - p.y, d = (p.x - q.x) * cal.sign; if (d > lo && d < hi && std::fabs(dy) < 15) c.push_back(dy); }
    if (c.size() < 2) return; int h[30] = {}; for (double x : c) h[std::min(29, (int)std::floor(x + 15))]++; int k = std::max_element(h, h + 30) - h; if (h[k] < 2 || (a.size() >= 4 && h[k] < 3)) return;
    double mid = k - 14.5, s = 0; int m = 0; for (double x : c) if (std::fabs(x - mid) <= 1) { s += x; m++; }
    delta = std::clamp(delta - o.TILT_GAIN * (s / m) / cal.f, -o.TILT_MAX, o.TILT_MAX); cal.set_tilt(delta); }

  void stereo(const vector<V2> &a, const vector<V2> &b, vector<V3> &X, vector<int> &ia, vector<int> &ib) {
    size_t na = a.size(), nb = b.size(); if (!na || !nb) return; vector<V2> ra, rb; for (auto p : a) ra.push_back(cal.rectify(0, p, 0, o.undist_iters)); for (auto p : b) rb.push_back(cal.rectify(1, p, delta, o.undist_iters));
    double lo = cal.f * cal.base / o.Z1, hi = cal.f * cal.base / o.Z0; vector<int> ca(na, 0), cb(nb, 0), pick(na, -1);
    for (size_t i = 0; i < na; i++) for (size_t j = 0; j < nb; j++) { double d = (ra[i].x - rb[j].x) * cal.sign; if (std::fabs(ra[i].y - rb[j].y) <= o.DOT_DY && d > lo && d < hi) { ca[i]++; cb[j]++; pick[i] = j; } }
    for (size_t i = 0; i < na; i++) if (ca[i] == 1 && cb[pick[i]] == 1) { int j = pick[i]; X.push_back(cal.to3d(ra[i].x, ra[i].y, ra[i].x - rb[j].x)); ia.push_back(i); ib.push_back(j); }
    fix_sign(X); }
  static void fix_sign(vector<V3> &X) { size_t neg = 0; for (auto &x : X) neg += x.z < 0; if (neg * 2 > X.size()) for (auto &x : X) x = x * -1.0; }

  struct PO { uint8_t cam; int mi, oi; V2 xy; };
  // Huber pose fit on fixed map dots: Levenberg-Marquardt, right-multiplied update. Returns the rms (px) of the final residuals.
  double fit_pose(T4 &P, const vector<PO> &m, const Cam *cams, vector<double> *err = nullptr) const {
    auto cost = [&](const T4 &Q, double *H, double *g) { M3 Rt = tr(Q.R); double c = 0; if (H) { std::fill(H, H + 36, 0); std::fill(g, g + 6, 0); }
      for (auto &q : m) { V3 X = Rt * (pos[q.mi] - Q.t); V2 px; double J[6]; if (!project(cams[q.cam], X, px, H ? J : nullptr)) { c += 2 * hub(50); continue; }
        double r[2] = {px.x - q.xy.x, px.y - q.xy.y}; for (int k = 0; k < 2; k++) { c += hub(r[k]); if (!H) continue; const double *j = J + 3 * k; double w = hubw(r[k]);
          double a[6] = {j[1] * X.z - j[2] * X.y, j[2] * X.x - j[0] * X.z, j[0] * X.y - j[1] * X.x, -j[0], -j[1], -j[2]};              // d rig point / dw = [X]x, / dt = -I
          for (int u = 0; u < 6; u++) { g[u] += w * a[u] * r[k]; for (int v = 0; v <= u; v++) H[6 * u + v] += w * a[u] * a[v]; } } }
      return c; };
    double H[36], g[6], lam = 1e-6, c = cost(P, H, g); bool fresh = true;
    for (int it = 0; it < 30; it++) { if (!fresh) c = cost(P, H, g); double A[36], I[36], p[6]; for (int u = 0; u < 6; u++) for (int v = 0; v <= u; v++) A[6 * u + v] = A[6 * v + u] = H[6 * u + v]; for (int u = 0; u < 6; u++) A[7 * u] *= 1 + lam;
      if (!inv6(A, I)) { lam = std::max(lam * 10, 1e-6); fresh = true; if (lam > 1e8) break; continue; }
      double big = 0; for (int u = 0; u < 6; u++) { p[u] = 0; for (int v = 0; v < 6; v++) p[u] -= I[6 * u + v] * g[v]; big = std::max(big, std::fabs(p[u]) * (u < 3 ? 400 : 1)); }   // rad -> mm at 400 mm
      T4 Q = step(P, p); double c2 = cost(Q, nullptr, nullptr); if (c2 <= c) { bool end = big < 1e-5 || c - c2 < 1e-10 * c; P = Q; lam = std::max(lam * .1, 1e-12); fresh = false; if (end) break; } else { lam *= 10; fresh = true; if (lam > 1e8) break; } }
    M3 Rt = tr(P.R); double s = 0; if (err) err->clear(); for (auto &q : m) { V2 px; double e = 50 * std::sqrt(2.); if (project(cams[q.cam], Rt * (pos[q.mi] - P.t), px)) e = std::hypot(px.x - q.xy.x, px.y - q.xy.y); s += e * e; if (err) err->push_back(e); }
    return std::sqrt(s / m.size()); }

  bool track2d(const T4 &T0, const vector<V2> *obs, T4 &out, int &nm, double &rms) {
    if (!o.PREDICT_FIRST) return track2d_(T0, obs, out, nm, rms, true);
    T4 a, b; int na, nb; double ra, rb; bool oa = track2d_(T0, obs, a, na, ra, false); if (oa && last_m.size() >= o.TRUST * (obs[0].size() + obs[1].size())) { out = a; nm = na; rms = ra; return true; }
    auto ma = last_m; bool ob = track2d_(T0, obs, b, nb, rb, true); if (oa && (!ob || ma.size() >= last_m.size())) { last_m = ma; out = a; nm = na; rms = ra; return true; }
    out = b; nm = nb; rms = rb; return ob; }
  bool track2d_(T4 T0, const vector<V2> *obs, T4 &out, int &nm, double &rms, bool search) {
    last_m.clear(); nm = 0; rms = INFINITY; vector<int> cf; bool enough; { int c = 0; for (size_t i = 0; i < pos.size(); i++) if (alive[i]) { cf.push_back(i); c += conf(i); } enough = c >= o.MIN_OBS_DOTS; } if ((int)cf.size() < o.MIN_OBS_DOTS) return false;
    vector<PO> m; vector<double> err; const double gates[3] = {12, 5, 3};
    for (int st = 0; st < 3; st++) { m.clear(); M3 Rt = tr(T0.R);
      for (int c = 0; c < 2; c++) { auto &ob = obs[c]; if (ob.empty()) continue; vector<V2> pv; vector<int> vi; for (int i : cf) { V2 p; if (project(cal.cam[c], Rt * (pos[i] - T0.t), p, nullptr, o.fold_guard)) { pv.push_back(p); vi.push_back(i); } } if (pv.empty()) continue;
        if (st == 0 && search) { vector<V2> D; double S2 = o.SEARCH_PX * o.SEARCH_PX; for (auto &a : ob) for (auto &b : pv) { double x = a.x - b.x, y = a.y - b.y; if (x * x + y * y < S2) D.push_back({x, y}); }      // vote a common shift
          int bi = -1, bv = 0; for (size_t i = 0; i < D.size(); i++) { int v = 0; for (auto &q : D) { double x = q.x - D[i].x, y = q.y - D[i].y; v += x * x + y * y <= 16; } if (v > bv) { bv = v; bi = i; } }
          if (bv >= 2) { V2 s; for (auto &q : D) { double x = q.x - D[bi].x, y = q.y - D[bi].y; if (x * x + y * y <= 16) { s.x += q.x; s.y += q.y; } } for (auto &p : pv) { p.x += s.x / bv; p.y += s.y / bv; } } }
        vector<std::pair<double, int>> best(pv.size(), {1e300, -1}); for (size_t i = 0; i < ob.size(); i++) { double bd = gates[st] * gates[st]; int bj = -1; for (size_t j = 0; j < pv.size(); j++) { double x = ob[i].x - pv[j].x, y = ob[i].y - pv[j].y, d = x * x + y * y; if (d < bd) { bd = d; bj = j; } } if (bj >= 0 && bd < best[bj].first) best[bj] = {bd, (int)i}; }
        for (size_t j = 0; j < pv.size(); j++) if (best[j].second >= 0) m.push_back({(uint8_t)c, vi[j], best[j].second, ob[best[j].second]}); }
      std::set<int> ids; bool anyc = false; for (auto &q : m) { ids.insert(q.mi); anyc |= conf(q.mi); }
      nm = m.size(); if (nm < o.MIN_OBS || (int)ids.size() < o.MIN_OBS_DOTS || (enough && !anyc)) return false; rms = fit_pose(T0, m, cal.cam, &err); }
    if (!(rms < o.MAX_PX)) return false; for (size_t i = 0; i < m.size(); i++) if (err[i] < 1.5) last_m.push_back({m[i].cam, m[i].mi, m[i].oi}); out = T0; return true; }

  static double median(vector<double> v) { std::sort(v.begin(), v.end()); size_t k = v.size(); return k % 2 ? v[k / 2] : .5 * (v[k / 2 - 1] + v[k / 2]); }
  bool rigid_fit(const vector<V3> &s, const vector<V3> &d, T4 &P, int &ni, double &rms) const {
    vector<uint8_t> m(s.size(), 1); vector<double> r(s.size());
    for (int it = 0; it < 4; it++) { vector<V3> a, b; for (size_t i = 0; i < s.size(); i++) if (m[i]) { a.push_back(s[i]); b.push_back(d[i]); } if (a.size() < 3) return false; P = kabsch(a, b);
      vector<double> in; for (size_t i = 0; i < s.size(); i++) { r[i] = norm(P * s[i] - d[i]); if (m[i]) in.push_back(r[i]); } double g = std::max(o.FIT_TOL, 2.5 * median(in)); vector<uint8_t> k(s.size()); for (size_t i = 0; i < s.size(); i++) k[i] = r[i] < g; if (k == m) break; m = k; }
    ni = 0; double q = 0; for (size_t i = 0; i < s.size(); i++) if (m[i]) { ni++; q += r[i] * r[i]; } rms = ni ? std::sqrt(q / ni) : INFINITY; return true; }

  bool track3d(const vector<V3> &X, T4 &out, int &nm, double &rms) {                      // stereo dots against the map: near the last pose, else anywhere
    nm = 0; rms = INFINITY; vector<V3> mp; for (int pass = 0; pass < 2 && (int)mp.size() < o.MIN_DOTS; pass++) { mp.clear(); for (size_t i = 0; i < pos.size(); i++) if (pass ? alive[i] : conf(i)) mp.push_back(pos[i]); }
    if ((int)mp.size() < o.MIN_DOTS || (int)X.size() < o.MIN_DOTS) return false;
    auto nn = [&](V3 x, double &d) { int b = 0; double q = 1e300; for (size_t i = 0; i < mp.size(); i++) { V3 e = mp[i] - x; double s = dot(e, e); if (s < q) { q = s; b = i; } } d = std::sqrt(q); return b; };
    auto nearby = [&](const T4 &P, double gate, vector<V3> &s, vector<V3> &t) { s.clear(); t.clear(); for (auto &x : X) { double d; int j = nn(P * x, d); if (d < gate) { s.push_back(x); t.push_back(mp[j]); } } };
    vector<V3> s, t; if (hasT) { nearby(T, o.NN_GATE, s, t); if ((int)s.size() >= o.MIN_DOTS && rigid_fit(s, t, out, nm, rms) && nm >= o.MIN_DOTS) return true; }
    // constellation search: three frame dots whose mutual distances match three map dots
    int M = mp.size(), K = X.size(); auto &D = sc.D; auto &pr = sc.pr; auto &nb = sc.nb; using P2 = Search::P2;
    if (sc.ver != map_ver || sc.M != M) { sc.ver = map_ver; sc.M = M; D.assign((size_t)M * M, 0); pr.clear(); for (int i = 0; i < M; i++) for (int j = 0; j < M; j++) { D[i * M + j] = norm(mp[i] - mp[j]); if (j > i && D[i * M + j] > 8) pr.push_back({D[i * M + j], i, j}); }   // the map doesn't change while lost: built once per loss
      std::sort(pr.begin(), pr.end(), [](const P2 &a, const P2 &b) { return a.l < b.l; });
      nb.resize((size_t)M * M); for (int a = 0; a < M; a++) { auto *r = &nb[(size_t)a * M]; for (int c = 0; c < M; c++) r[c] = {(float)D[a * M + c], c}; std::sort(r, r + M); } }   // each map dot's others by distance
    const double tol = 1.5; int bn = 0; T4 B; int goal = std::min<int>(K, std::max(8., std::ceil(.8 * std::min(K, M))));   // K: can't explain more dots than the frame has
    // every group of 3 frame dots once, in random order, at most 300 (drawing 300 at random tried each of a 7-dot frame's 35 groups ~9 times)
    vector<std::array<uint8_t, 3>> tri; int Kc = std::min(K, 64); for (int i = 0; i < Kc; i++) for (int j = i + 1; j < Kc; j++) for (int k = j + 1; k < Kc; k++) tri.push_back({(uint8_t)i, (uint8_t)j, (uint8_t)k}); std::shuffle(tri.begin(), tri.end(), rng); if (tri.size() > 300) tri.resize(300);
    for (size_t it = 0; it < tri.size() && bn < goal; it++) { int i = tri[it][0], j = tri[it][1], k = tri[it][2]; double ij = norm(X[i] - X[j]), ik = norm(X[i] - X[k]), jk = norm(X[j] - X[k]); if (std::min({ij, ik, jk}) < 8) continue;
      auto lo = std::lower_bound(pr.begin(), pr.end(), ij - tol, [](const P2 &a, double v) { return a.l < v; }); for (; lo != pr.end() && lo->l < ij + tol; ++lo) for (int sw = 0; sw < 2; sw++) { int a = sw ? lo->b : lo->a, b = sw ? lo->a : lo->b;
        auto *r = &nb[(size_t)a * M]; for (auto *e = std::lower_bound(r, r + M, std::make_pair(float(ik - tol - 1e-3), -1)); e < r + M && e->first < ik + tol + 1e-3; ++e) { int c = e->second; if (!(std::fabs(D[a * M + c] - ik) < tol && std::fabs(D[b * M + c] - jk) < tol)) continue; T4 P = kabsch({X[i], X[j], X[k]}, {mp[a], mp[b], mp[c]}); int q = 0; for (auto &x : X) { double d; nn(P * x, d); q += d < o.FIT_TOL; } if (q > bn) { bn = q; B = P; } } } }
    nm = bn; if (bn < 3) return false; for (int it = 0; it < 3; it++) { nearby(B, o.FIT_TOL, s, t); if (s.size() < 3) break; B = kabsch(s, t); } nearby(B, o.FIT_TOL, s, t); nm = s.size(); if (nm < o.MIN_DOTS) return false;
    nearby(B, o.FIT_TOL * 1.5, s, t); int ni; if (rigid_fit(s, t, out, ni, rms) && ni >= o.MIN_DOTS) { nm = ni; return true; } rms = INFINITY; return false; }

  T4 predict() const { if (!hasPrev || last_ok <= fprev) return T; T4 r = inv(Tprev) * T; double k = std::min((nf - last_ok) / double(last_ok - fprev), 5.); return T * T4{expm(logm(r.R) * k), r.t * k}; }

  void grow(const T4 &P, const vector<V2> *obs, std::map<std::pair<int, int>, int> &fobs) {   // unmatched single-camera dots -> rays -> new dots where they cross
    std::set<std::pair<int, int>> used; for (auto &q : fobs) used.insert(q.first);
    for (int c = 0; c < 2; c++) { M3 Rct = tr(cal.cam[c].R); V3 org = P * ((Rct * cal.cam[c].t) * -1.0);
      for (int oi = 0; oi < (int)obs[c].size(); oi++) { if (used.count({c, oi})) continue; V2 u = cal.undist(c, obs[c][oi], o.undist_iters); V3 d = P.R * (Rct * V3{u.x, u.y, 1}); d = d * (1 / norm(d));
        struct Hit { double gap; int k; V3 x; }; vector<Hit> h; double ca = std::cos(o.RAY_ANGLE * M_PI / 180);
        for (size_t k = 0; k < rays.size(); k++) { V3 w = rays[k].o - org; double b = dot(rays[k].d, d); if (b > ca) continue; double den = 1 - b * b; if (den < 1e-12) continue; double wd = dot(w, d), wq = dot(rays[k].d, w), s1 = (wd - b * wq) / den, s2 = -(wq - b * wd) / den;
          if (!(s1 > o.Z0 && s1 < o.Z1 && s2 > o.Z0 && s2 < o.Z1)) continue; V3 p1 = org + d * s1, p2 = rays[k].o + rays[k].d * s2; double g = norm(p1 - p2); if (g < o.RAY_GAP) h.push_back({g, (int)k, (p1 + p2) * .5}); }
        bool made = false;
        if (!h.empty()) { std::sort(h.begin(), h.end(), [](const Hit &a, const Hit &b) { return a.gap < b.gap; }); V3 x = h[0].x; bool uniq = h.size() == 1 || h[1].gap > 2 * h[0].gap + .2 || norm(h[1].x - x) < 1; double nd; bool nearb = nearest(x, nd) >= 0 && nd < o.MAP_TOL;
          if (uniq && !nearb) { int id = add(x); fobs[{c, oi}] = id; vector<uint8_t> kill(rays.size(), 0); for (auto &q : h) if (norm(q.x - x) < 1) { auto &r = rays[q.k]; auto it = rec.find(r.f); if (it != rec.end()) it->second.obs.push_back({r.cam, id, r.xy}); kill[q.k] = 1; }
            size_t w = 0; for (size_t k = 0; k < rays.size(); k++) if (!kill[k]) rays[w++] = rays[k]; rays.resize(w); made = true; } }
        if (!made) rays.push_back({org, d, nf, (uint8_t)c, obs[c][oi]}); } }
    rays.erase(std::remove_if(rays.begin(), rays.end(), [&](const Ray &r) { return r.f <= nf - o.RAY_KEEP; }), rays.end()); }

  // how well its dots pin a pose down: expected error (mm) of a point 400 mm in front of the rig for 0.3 px dot noise
  double pose_sigma(const T4 &P, const vector<Obs> &obs, double dl) const {
    double H[36] = {}, I[36]; Cam B = cal.tilted(dl); M3 Rt = tr(P.R); for (auto &q : obs) { if (!alive[q.dot]) continue; V3 X = Rt * (pos[q.dot] - P.t); V2 px; double J[6]; if (!project(q.cam ? B : cal.cam[0], X, px, J)) continue;
      if (std::hypot(px.x - q.xy.x, px.y - q.xy.y) > 3) continue; for (int k = 0; k < 2; k++) { const double *j = J + 3 * k; double a[6] = {j[1] * X.z - j[2] * X.y, j[2] * X.x - j[0] * X.z, j[0] * X.y - j[1] * X.x, -j[0], -j[1], -j[2]}; for (int u = 0; u < 6; u++) for (int v = 0; v < 6; v++) H[6 * u + v] += a[u] * a[v]; } }
    for (int u = 0; u < 6; u++) H[7 * u] += 1e-9; if (!inv6(H, I)) return 1e9; double s = 0; const double z = 400;                    // point moves by w x (0,0,z) + dt
    double G[3][6] = {{0, z, 0, 1, 0, 0}, {-z, 0, 0, 0, 1, 0}, {0, 0, 0, 0, 0, 1}}; for (auto &g : G) for (int u = 0; u < 6; u++) for (int v = 0; v < 6; v++) s += g[u] * I[6 * u + v] * g[v]; return .3 * std::sqrt(s); }

  // ---- one synced frame pair
  Info process(const Frame &fr) {
    int nd = fr.dots[0].size() + fr.dots[1].size(); bool dots;
    if (!o.interleave || nd >= 3) dots = true; else if (has_ml) dots = fr.mean > 3 * ml + .5; else dots = !last_dots;
    if (!dots) { ml = has_ml ? .9 * ml + .1 * fr.mean : fr.mean; has_ml = true; } last_dots = dots; double t0 = now_ms(); Info in;
    if (dots) { in = process_dots(fr); if (in.ok) in.laser = place_pending(); t_pose.push_back(now_ms() - t0); maybe_optimize(); }
    else { nf++; vector<V3> L = laser_rig(fr); if (!L.empty()) pending.push_back({nf, std::move(L)}); t_laser.push_back(now_ms() - t0); }
    return in; }

  // After a gap the old pose is no guide, and 3 dots can be fitted to the wrong ones: ask for >= 4 dots, a tight fit, most of what the
  // cameras see explained by the map, and a geometry that pins the pose down. Uses the matches of the last track2d.
  bool relock_ok(const T4 &P, const vector<V2> *ob, double rms) const {
    std::set<int> d; vector<Obs> v; for (auto &q : last_m) { d.insert(q.dot); v.push_back({q.cam, q.dot, ob[q.cam][q.oi]}); }
    return (int)d.size() >= o.RELOCK_DOTS && rms < o.RELOCK_PX && last_m.size() >= o.RELOCK_SHARE * (ob[0].size() + ob[1].size()) && pose_sigma(P, v, delta) < o.RELOCK_SIGMA; }

  Info process_dots(const Frame &fr) {
    nf++; n_dotf++; Info in; in.dots = true; const vector<V2> *ob = fr.dots; update_tilt(ob[0], ob[1]); vector<V3> X; vector<int> ia, ib; stereo(ob[0], ob[1], X, ia, ib); in.n3d = X.size();
    if (pos.empty()) { if ((int)X.size() >= o.INIT_DOTS) { T = {}; hasT = true; auto ids = map_update(X); Rec r; r.T = T; r.delta = delta; for (size_t k = 0; k < X.size(); k++) { r.obs.push_back({0, ids[k], ob[0][ia[k]]}); r.obs.push_back({1, ids[k], ob[1][ib[k]]}); } rec[nf] = r; in.ok = true; in.match = X.size(); in.rms = 0; in.how = "init"; } }
    else { T4 P; bool ok = false, two = false; if (hasT) { ok = two = track2d(predict(), ob, P, in.match, in.rms); in.how = "2D"; }
      bool prove = o.RELOCK_GAP > 0 && hasT && nf - last_ok > o.RELOCK_GAP && n_conf() >= o.RELOCK_DOTS; if (ok && prove && !relock_ok(P, ob, in.rms)) { ok = two = false; n_unproven++; }
      if (!ok) { ok = track3d(X, P, in.match, in.rms); in.how = "3D"; if (!(in.rms < o.FIT_TOL)) ok = false;
        if (ok && (prove || (o.PROVE_3D && hasT && n_conf() >= o.RELOCK_DOTS))) { T4 P2; int m2; double r2; if (track2d(P, ob, P2, m2, r2) && relock_ok(P2, ob, r2)) { P = P2; two = true; in.match = m2; in.rms = r2; } else { ok = false; n_unproven++; } } }
      if (ok && std::string(in.how) == "3D") reloc.push_back({nf, in.match, (int)X.size(), nf - last_ok, norm(P.t - T.t)}); if (ok && hasT) { int gap = nf - last_ok; if (norm(P.t - T.t) > o.JUMP_MM * gap || angle(tr(P.R) * T.R) * 180 / M_PI > o.JUMP_DEG * gap) { in.jump = true; n_jumps++; ok = false; } }
      if (ok) { Tprev = T; hasPrev = true; fprev = last_ok; T = P; in.ok = true; std::map<std::pair<int, int>, int> fobs; vector<V3> W; for (auto &x : X) W.push_back(P * x); auto ids = map_update(W); for (size_t k = 0; k < X.size(); k++) fobs[{0, ia[k]}] = fobs[{1, ib[k]}] = ids[k];
        if (two) { std::set<int> s; for (auto &q : last_m) { fobs.insert({{q.cam, q.oi}, q.dot}); s.insert(q.dot); } for (int g : s) seen[g]++; }
        grow(P, ob, fobs); Rec r; r.T = P; r.delta = delta; for (auto &q : fobs) r.obs.push_back({(uint8_t)q.first.first, q.second, ob[q.first.first][q.first.second]}); rec[nf] = std::move(r); } }
    if (in.ok) { n_ok++; last_ok = nf; } return in; }

  int place_pending() { int f1 = nf, f0 = prev_dot_ok, out = 0; prev_dot_ok = f1; for (auto &q : pending) { int f = q.first; if (f0 < 0 || f < f0 || f1 - f0 > o.INTERP_MAX_GAP) { n_drop++; continue; } Rec r; r.interp = true; r.f0 = f0; r.f1 = f1; r.a = (f - f0) / double(f1 - f0); r.T = interp(rec[f0].T, rec[f1].T, r.a); out += q.second.size(); r.L = pts(std::move(q.second)); rec[f] = std::move(r); placed.push_back(f); } pending.clear(); return out; }

  // ---- laser
  vector<V3> laser_rig(const Frame &fr) {
    const int H = 800; vector<V3> L; vector<vector<float>> r[2]; double sh = cal.f * delta;
    for (int c = 0; c < 2; c++) { r[c].resize(H); for (auto &p : fr.peaks[c]) { int y = (int)p[1]; if (c && delta) y = (int)std::nearbyint((float)(p[1] + sh)); if (y >= 0 && y < H) r[c][y].push_back(p[0]); } }
    double lo = cal.f * cal.base / o.Z1, hi = cal.f * cal.base / o.Z0; for (int y = 0; y < H; y++) { auto &a = r[0][y], &b = r[1][y]; if (a.empty() || a.size() != b.size() || a.size() > 4) continue; std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end()); for (size_t i = 0; i < a.size(); i++) { double d = (double)a[i] - b[i], s = d * cal.sign; if (s > lo && s < hi) L.push_back(cal.to3d(a[i], y, d)); } }
    fix_sign(L); kept[1] += L.size();
    if (planes.empty()) { plane_buf += L.size(); if ((int)plane_buf >= o.PLANE_FIT_PTS) fit_planes(L); }
    if (!planes.empty()) { L = on_plane(L); kept[0] += L.size(); } return o.GRAZE_DEG > 0 ? not_grazing(L) : L; }
  // Streaks: where the laser line runs almost along camera A's line of sight (a surface seen edge-on), its points smear out
  // along that line of sight. The line's direction here = its neighbours in the rows above / below (the points come row by
  // row); drop points whose line is within GRAZE_DEG of the view ray, and lone points with no neighbour within 4 mm.
  vector<V3> not_grazing(const vector<V3> &L) {
    vector<V3> out; out.reserve(L.size()); const double c = std::cos(o.GRAZE_DEG * M_PI / 180), gap2 = 16;
    for (size_t i = 0; i < L.size(); i++) { int a = -1, b = -1; double da = gap2, db = gap2;
      for (size_t j = i >= 8 ? i - 8 : 0; j < i; j++) { V3 e = L[j] - L[i]; double d = dot(e, e); if (d > 1e-12 && d < da) { da = d; a = j; } }
      for (size_t j = i + 1; j < L.size() && j <= i + 8; j++) { V3 e = L[j] - L[i]; double d = dot(e, e); if (d > 1e-12 && d < db) { db = d; b = j; } }
      if (a < 0 && b < 0) { n_graze++; continue; }                                                // alone: a speck
      V3 t = (b >= 0 ? L[b] : L[i]) - (a >= 0 ? L[a] : L[i]); double tl = norm(t), pl = norm(L[i]);
      if (tl > 1e-9 && pl > 1e-9 && std::fabs(dot(t, L[i])) / (tl * pl) > c) { n_graze++; continue; }
      out.push_back(L[i]); }
    return out; }
  long n_graze = 0;
  // Fast mode lights both lasers in one frame: then the frame holds two lines, and each point is kept if it lies on
  // EITHER laser plane (a point paired with the wrong line between the cameras lies on neither and goes).
  mutable long n_dual = 0;
  vector<V3> on_plane(const vector<V3> &L) const { size_t bk = 0; int bn = -1, cn[2] = {0, 0}; for (size_t k = 0; k < planes.size(); k++) { int c = 0; for (auto &p : L) c += std::fabs(dot(planes[k].n, p) - planes[k].c) < o.PLANE_TOL; if (k < 2) cn[k] = c; if (c > bn) { bn = c; bk = k; } }
    if (planes.size() == 2 && cn[1 - bk] >= std::max(20, bn / 4)) { n_dual++; vector<V3> r; for (auto &p : L) if (std::fabs(dot(planes[0].n, p) - planes[0].c) < o.PLANE_TOL || std::fabs(dot(planes[1].n, p) - planes[1].c) < o.PLANE_TOL) r.push_back(p); return r; } vector<V3> r; for (auto &p : L) if (std::fabs(dot(planes[bk].n, p) - planes[bk].c) < o.PLANE_TOL) r.push_back(p); return r; }
  Plane ransac(const vector<V3> &P, int &cnt) {
    // votes on a thinned sample (every k-th point, ~4000), final fit on all points
    size_t st = std::max<size_t>(1, P.size() / 4000); Plane b{{0, 0, 1}, 0}; int bn = 0; for (int it = 0; it < 500; it++) { V3 a = P[rng() % P.size()], q = P[rng() % P.size()], r = P[rng() % P.size()], m = cross(q - a, r - a); double l = norm(m); if (l < 1e-6) continue; m = m * (1 / l); double c = dot(m, a); int k = 0; for (size_t i = 0; i < P.size(); i += st) k += std::fabs(dot(m, P[i]) - c) < .5; if (k > bn) { bn = k; b = {m, c}; } }
    V3 mean; cnt = 0; for (auto &p : P) if (std::fabs(dot(b.n, p) - b.c) < .5) { mean = mean + p; cnt++; } if (cnt < 3) return b; mean = mean * (1. / cnt); double C[3][3] = {}, w[3], v[3][3]; for (auto &p : P) if (std::fabs(dot(b.n, p) - b.c) < .5) { V3 e = p - mean; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C[i][j] += e[i] * e[j]; }
    jacobi<3>(C, w, v); int k = std::min_element(w, w + 3) - w; V3 m{v[0][k], v[1][k], v[2][k]}; return {m, dot(m, mean)}; }
  void fit_planes(const vector<V3> &extra) {
    vector<V3> P = extra; for (auto &r : rec) if (r.second.L) P.insert(P.end(), r.second.L->begin(), r.second.L->end()); for (auto &q : pending) P.insert(P.end(), q.second.begin(), q.second.end()); int k1, k2; Plane a = ransac(P, k1); if (k1 < .15 * P.size()) { plane_buf = 0; return; }
    vector<V3> rest; for (auto &p : P) if (std::fabs(dot(a.n, p) - a.c) > 3) rest.push_back(p); planes = {a}; if (rest.size() >= 1000) { Plane b = ransac(rest, k2); if (std::acos(std::min(1., std::fabs(dot(a.n, b.n)))) * 180 / M_PI >= o.PLANE_MIN_ANGLE && k2 >= .1 * k1) planes.push_back(b); }
    epoch++; for (auto &r : rec) if (r.second.L) { r.second.L = pts(on_plane(*r.second.L)); kept[0] += r.second.L->size(); } for (auto &q : pending) q.second = on_plane(q.second); }

  // ---- drift cleanup: merge duplicate dots + bundle adjustment
  std::unordered_map<int, int> merge_duplicates() const {
    int N = pos.size(); vector<vector<int>> fr(N); for (auto &r : rec) for (auto &q : r.second.obs) if (alive[q.dot] && (fr[q.dot].empty() || fr[q.dot].back() != r.first)) fr[q.dot].push_back(r.first);
    struct E { double d; int a, b; }; vector<E> e; for (int i = 0; i < N; i++) if (alive[i]) for (int j = i + 1; j < N; j++) if (alive[j]) { double d = norm(pos[i] - pos[j]); if (d <= o.MERGE_MM) e.push_back({d, i, j}); } std::sort(e.begin(), e.end(), [](const E &a, const E &b) { return a.d < b.d; });
    vector<int> par(N); for (int i = 0; i < N; i++) par[i] = i; auto root = [&](int i) { while (par[i] != i) i = par[i] = par[par[i]]; return i; };
    for (auto &q : e) { int a = root(q.a), b = root(q.b); if (a == b) continue; auto &x = fr[a], &y = fr[b]; bool both = false; for (size_t i = 0, j = 0; i < x.size() && j < y.size();) { if (x[i] == y[j]) { both = true; break; } if (x[i] < y[j]) i++; else j++; } if (both) continue; if (dbg) fprintf(stderr, "merge at frame %d%s: dots %d(%zu frames %d-%d) + %d(%zu frames %d-%d) %.1f mm apart\n", rec.rbegin()->first, dbg_final ? " FINAL" : "", a, x.size(), x.empty() ? 0 : x.front(), x.empty() ? 0 : x.back(), b, y.size(), y.empty() ? 0 : y.front(), y.empty() ? 0 : y.back(), norm(pos[a] - pos[b]));
      if (x.size() < y.size()) std::swap(a, b); vector<int> u; std::merge(fr[a].begin(), fr[a].end(), fr[b].begin(), fr[b].end(), std::back_inserter(u)); fr[a] = std::move(u); par[b] = a; }
    std::unordered_map<int, int> m; for (int i = 0; i < N; i++) if (alive[i] && root(i) != i) m[i] = root(i); return m; }

  struct BaStat { int poses, dots, obs, iters; double r0, r1; }; vector<BaStat> ba_log; double tm[4] = {0, 0, 0, 0};   // ms in: linearise, Schur, solve, cost
  // poses of frames `fid` (first fixed) + dots seen in >= 2 of them; Huber cost over both cameras
  void bundle(const vector<int> &fid, int max_it, int nth = 1) {
    int nP = fid.size(), N = pos.size(); vector<T4> P(nP); vector<int> cnt(N, 0), last(N, -1); struct O { int p, d; uint8_t c; V2 xy; int cam; }; vector<O> ob;
    for (int p = 0; p < nP; p++) for (auto &q : rec[fid[p]].obs) if (alive[q.dot] && last[q.dot] != p) { last[q.dot] = p; cnt[q.dot]++; }
    vector<int> di(N, -1), dl; for (int i = 0; i < N; i++) if (cnt[i] >= 2) { di[i] = dl.size(); dl.push_back(i); } int nD = dl.size(); if (nD < 4) return;
    vector<Cam> cb(nP); for (int p = 0; p < nP; p++) { Rec &r = rec[fid[p]]; P[p] = r.T; cb[p] = cal.tilted(r.delta); for (auto &q : r.obs) if (di[q.dot] >= 0) ob.push_back({p, di[q.dot], q.cam, q.xy, 0}); }
    vector<V3> X(nD); for (int i = 0; i < nD; i++) X[i] = pos[dl[i]];
    // slots: one per (pose, dot), so a dot seen by both cameras in a frame is one block in the Schur step, not two (4x less work there)
    vector<size_t> st(nP + 1, 0); vector<int> sd, slot(ob.size()); { vector<int> at(nD, -1); size_t k = 0; for (int p = 0; p < nP; p++) { st[p] = sd.size(); for (; k < ob.size() && ob[k].p == p; k++) { int d = ob[k].d; if (at[d] < (int)st[p] || at[d] >= (int)sd.size() || sd[at[d]] != d) { at[d] = sd.size(); sd.push_back(d); } slot[k] = at[d]; } } st[nP] = sd.size(); }
    const vector<T4> P0 = P; double kt = o.PRIOR_MM > 0 ? .09 / (o.PRIOR_MM * o.PRIOR_MM) : 0, kr = kt * 400 * 400;
    auto off = [&](int p, const T4 &Q, double *e) { M3 R0 = tr(P0[p].R); V3 w = logm(R0 * Q.R), d = R0 * (Q.t - P0[p].t); for (int u = 0; u < 3; u++) { e[u] = w[u]; e[3 + u] = d[u]; } };
    auto cost = [&](const vector<T4> &P, const vector<V3> &X, vector<double> *res) { double c = 0; if (res) res->clear(); if (kt > 0) for (int p = 1; p < nP; p++) { double e[6]; off(p, P[p], e); for (int u = 0; u < 6; u++) c += (u < 3 ? kr : kt) * e[u] * e[u]; } for (auto &q : ob) { V2 px; double a = 30, b = 30; if (project(q.c ? cb[q.p] : cal.cam[0], tr(P[q.p].R) * (X[q.d] - P[q.p].t), px)) { a = px.x - q.xy.x; b = px.y - q.xy.y; } c += hub(a) + hub(b); if (res) res->push_back(std::hypot(a, b)); } return c; };
    vector<double> res; double c = cost(P, X, &res), r0 = median(res), lam = 1e-4; int it = 0, n3 = 3 * nD; vector<double> S, g, U((size_t)nP * 36), gp((size_t)nP * 6), V((size_t)nD * 9), gd(n3), W(sd.size() * 18), Ui((size_t)nP * 36); vector<T4> P2; vector<V3> X2; bool lin = true; vector<vector<double>> Sx, gx;
    for (; it < max_it; it++) { double q0 = now_ms();
      if (lin) { std::fill(U.begin(), U.end(), 0); std::fill(gp.begin(), gp.end(), 0); std::fill(V.begin(), V.end(), 0); std::fill(gd.begin(), gd.end(), 0); std::fill(W.begin(), W.end(), 0);
        if (kt > 0) for (int p = 1; p < nP; p++) { double e[6]; off(p, P[p], e); for (int u = 0; u < 6; u++) { double k = u < 3 ? kr : kt; U[36 * p + 7 * u] += k; gp[6 * p + u] += k * e[u]; } }
        for (size_t k = 0; k < ob.size(); k++) { auto &q = ob[k]; M3 Rt = tr(P[q.p].R); V3 x = Rt * (X[q.d] - P[q.p].t); V2 px; double J[6]; if (!project(q.c ? cb[q.p] : cal.cam[0], x, px, J)) continue; double r[2] = {px.x - q.xy.x, px.y - q.xy.y};
          for (int e = 0; e < 2; e++) { const double *j = J + 3 * e; double w = hubw(r[e]), a[6] = {j[1] * x.z - j[2] * x.y, j[2] * x.x - j[0] * x.z, j[0] * x.y - j[1] * x.x, -j[0], -j[1], -j[2]}, b[3]; for (int u = 0; u < 3; u++) b[u] = j[0] * Rt[0][u] + j[1] * Rt[1][u] + j[2] * Rt[2][u];
            double *u_ = &U[36 * q.p], *v_ = &V[9 * q.d], *w_ = &W[18 * slot[k]]; if (q.p) for (int u = 0; u < 6; u++) { gp[6 * q.p + u] += w * a[u] * r[e]; for (int v = 0; v < 6; v++) u_[6 * u + v] += w * a[u] * a[v]; for (int v = 0; v < 3; v++) w_[3 * u + v] += w * a[u] * b[v]; }
            for (int u = 0; u < 3; u++) { gd[3 * q.d + u] += w * b[u] * r[e]; for (int v = 0; v < 3; v++) v_[3 * u + v] += w * b[u] * b[v]; } } } lin = false; } double q1 = now_ms(); tm[0] += q1 - q0;
      S.assign((size_t)n3 * n3, 0); g.assign(n3, 0); for (int d = 0; d < nD; d++) for (int u = 0; u < 3; u++) { g[3 * d + u] = -gd[3 * d + u]; for (int v = 0; v < 3; v++) S[(size_t)(3 * d + u) * n3 + 3 * d + v] = V[9 * d + 3 * u + v] * (u == v ? 1 + lam : 1) + (u == v ? 1e-9 : 0); }
      std::atomic<bool> ok{true}; if (nth > 1) { Sx.resize(nth - 1); gx.resize(nth - 1); for (auto &v : Sx) v.assign((size_t)n3 * n3, 0); for (auto &v : gx) v.assign(n3, 0); }
      par_for(nP - 1, nth, 32, [&](int p1, int t) { int p = p1 + 1; if (st[p] == st[p + 1] || !ok) return; double *Sp = t ? Sx[t - 1].data() : S.data(), *gq = t ? gx[t - 1].data() : g.data();       // each thread its own S, added up below
        double A[36]; std::copy(&U[36 * p], &U[36 * p] + 36, A); for (int u = 0; u < 6; u++) A[7 * u] = A[7 * u] * (1 + lam) + 1e-9; double *I = &Ui[36 * p]; if (!inv6(A, I)) { ok = false; return; }
        size_t m = st[p + 1] - st[p]; double Y[18]; for (size_t i = 0; i < m; i++) { size_t ki = st[p] + i; const double *wi = &W[18 * ki]; for (int a = 0; a < 3; a++) for (int u = 0; u < 6; u++) { double s = 0; for (int v = 0; v < 6; v++) s += wi[3 * v + a] * I[6 * v + u]; Y[6 * a + u] = s; }
          int di_ = 3 * sd[ki]; for (int a = 0; a < 3; a++) for (int u = 0; u < 6; u++) gq[di_ + a] += Y[6 * a + u] * gp[6 * p + u];
          for (size_t j = 0; j < m; j++) { size_t kj = st[p] + j; int dj = 3 * sd[kj]; if (dj > di_) continue; const double *wj = &W[18 * kj]; for (int a = 0; a < 3; a++) { double *s = &Sp[(size_t)(di_ + a) * n3 + dj]; for (int b = 0; b < 3; b++) for (int u = 0; u < 6; u++) s[b] -= Y[6 * a + u] * wj[3 * u + b]; } } } });
      if (nth > 1) { par_for(n3, nth, 16, [&](int i, int) { double *r = &S[(size_t)i * n3]; for (auto &v : Sx) { const double *q = &v[(size_t)i * n3]; for (int j = 0; j <= i + 2 && j < n3; j++) r[j] += q[j]; } }); for (auto &v : gx) for (int i = 0; i < n3; i++) g[i] += v[i]; }
      double q2 = now_ms(); tm[1] += q2 - q1; bool cok = ok && chol(S, g, n3, nth); double q3 = now_ms(); tm[2] += q3 - q2;
      if (!cok) { lam = std::max(lam * 10, 1e-6); if (lam > 1e8) break; continue; }
      P2 = P; X2 = X; for (int d = 0; d < nD; d++) X2[d] = X[d] + V3{g[3 * d], g[3 * d + 1], g[3 * d + 2]}; for (int p = 1; p < nP; p++) { if (st[p] == st[p + 1]) continue; double b[6], q[6]; for (int u = 0; u < 6; u++) b[u] = -gp[6 * p + u]; for (size_t k = st[p]; k < st[p + 1]; k++) for (int u = 0; u < 6; u++) for (int v = 0; v < 3; v++) b[u] -= W[18 * k + 3 * u + v] * g[3 * sd[k] + v]; for (int u = 0; u < 6; u++) { q[u] = 0; for (int v = 0; v < 6; v++) q[u] += Ui[36 * p + 6 * u + v] * b[v]; } P2[p] = step(P[p], q); }
      double c2 = cost(P2, X2, nullptr); tm[3] += now_ms() - q3;
      if (c2 < c) { bool end = c - c2 < (max_it > o.OPT_NFEV ? o.FINAL_RTOL : 1e-6) * c; P.swap(P2); X.swap(X2); c = c2; lam = std::max(lam * .2, 1e-9); lin = true; if (end) { it++; break; } } else { lam *= 8; if (lam > 1e8) break; } }
    cost(P, X, &res); ba_log.push_back({nP, nD, (int)ob.size(), it, r0, median(res)}); for (int p = 0; p < nP; p++) rec[fid[p]].T = P[p]; for (int i = 0; i < nD; i++) pos[dl[i]] = X[i]; for (int i = 0; i < N; i++) moved[i] = di[i] >= 0; }
  bool dbg = false, dbg_final = false; vector<uint8_t> moved; struct Reloc { int f, inl, n, gap; double mm; }; vector<Reloc> reloc;

  // ~10% of dot centres are 1-2 px off (seen at a slant, half hidden, crossed by the laser); one bad dot tilts the whole
  // frame. Between the two final rounds: sightings more than DOT_TRIM x the typical error (and > 1 px) are dropped, then
  // everything is solved again without them. A frame keeps at least 6 sightings.
  int n_trimmed = 0;
  void trim_dots(const vector<int> &fid) {
    vector<double> all; std::map<int, vector<double>> per;
    for (int f : fid) { Rec &r = rec[f]; Cam cb = cal.tilted(r.delta); M3 Rt = tr(r.T.R); auto &e = per[f];
      for (auto &q : r.obs) { V2 px; double d = 99; if (q.dot >= 0 && q.dot < (int)pos.size() && project(q.cam ? cb : cal.cam[0], Rt * (pos[q.dot] - r.T.t), px)) d = std::hypot(px.x - q.xy.x, px.y - q.xy.y); e.push_back(d); all.push_back(d); } }
    if (all.size() < 100) return; double med = median(all), cut = std::max(1.0, o.DOT_TRIM * med);
    for (int f : fid) { Rec &r = rec[f]; auto &e = per[f]; size_t keep = 0; for (double d : e) keep += d <= cut; if (keep < 6) continue; vector<Obs> ob; for (size_t i = 0; i < r.obs.size(); i++) if (e[i] <= cut) ob.push_back(r.obs[i]); else n_trimmed++; r.obs.swap(ob); }
    printf("dot trim: typical error %.2f px, dropped %d sightings over %.2f px\n", med, n_trimmed, cut); }
  void optimize(bool all) {
    dbg_final = all; map_ver++;
    vector<int> fs, fid; for (auto &r : rec) if (!r.second.obs.empty() && (o.WEAK_MM <= 0 || fs.empty() || pose_sigma(r.second.T, r.second.obs, r.second.delta) < o.WEAK_MM)) fs.push_back(r.first); if (fs.size() < 3) return; for (size_t i = 0; i < fs.size(); i += all ? 1 : o.OPT_KF) fid.push_back(fs[i]); if (fid.back() != fs.back()) fid.push_back(fs.back());
    std::map<int, T4> old; for (auto &r : rec) old[r.first] = r.second.T;
    for (int round = 0; round < (all ? 2 : 1); round++) { auto m = merge_duplicates(); for (auto &q : m) { merged.push_back(q); n[q.second] += n[q.first]; seen[q.second] += seen[q.first]; alive[q.first] = 0; } if (!m.empty()) for (auto &r : rec) for (auto &q : r.second.obs) { auto it = m.find(q.dot); if (it != m.end()) q.dot = it->second; }
      moved.assign(pos.size(), 0); bundle(fid, all ? 40 : o.OPT_NFEV, all ? o.FINAL_THREADS : 1); if (all && round == 0 && o.DOT_TRIM > 0) trim_dots(fid); }
    vector<T4> corr; for (int f : fid) corr.push_back(rec[f].T * inv(old[f])); size_t k = 0;                     // other frames: blend of the corrections on either side
    for (auto &r : rec) { int f = r.first; while (k + 1 < fid.size() && fid[k + 1] <= f) k++; if (fid[k] == f || r.second.interp) continue;
      T4 a = corr[k] * old[f]; if (o.WEAK_MM > 0 && f > fid[k] && k + 1 < fid.size()) a = interp(a, corr[k + 1] * old[f], (f - fid[k]) / double(fid[k + 1] - fid[k])); r.second.T = a; }
    for (auto &r : rec) if (r.second.interp) r.second.T = interp(rec[r.second.f0].T, rec[r.second.f1].T, r.second.a);
    T = corr.back() * T; if (hasPrev) Tprev = corr.back() * Tprev; rays.clear(); epoch++; }

  // ---- the same cleanup next to the running scan: solve on a copy, then carry the result over
  struct Job { std::unique_ptr<Tracker> t; std::thread th; std::atomic<bool> done{false}; T4 T0; int last = 0; size_t N0 = 0; double ms = 0; }; std::unique_ptr<Job> job;
  vector<std::pair<int, int>> merged; vector<double> t_swap;                 // t_swap: what starting / taking over a cleanup costs the live thread
  Tracker() = default; Tracker(const Tracker &) = delete; ~Tracker() { if (job && job->th.joinable()) job->th.join(); }
  void maybe_optimize() {
    if (!o.ba) return; double t0 = now_ms(); if (job && (o.lag ? nf - job->last >= o.lag : (bool)job->done)) { job->th.join(); apply(*job); t_ba.push_back(job->ms); job.reset(); t_swap.push_back(now_ms() - t0); }
    if (job || n_ok - last_opt < o.OPT_EVERY || rec.size() <= 20) return; last_opt = n_ok; t0 = now_ms();
    if (!o.async) { optimize(false); t_ba.push_back(now_ms() - t0); return; }
    job = std::make_unique<Job>(); Job *j = job.get(); j->t = std::make_unique<Tracker>(); Tracker &c = *j->t; c.cal = cal; c.o = o; c.dbg = dbg; c.pos = pos; c.n = n; c.seen = seen; c.alive = alive; c.T = T; j->T0 = T; j->last = rec.rbegin()->first; j->N0 = pos.size();
    for (auto &r : rec) if (!r.second.interp) { Rec q; q.T = r.second.T; q.delta = r.second.delta; q.obs = r.second.obs; c.rec.emplace_hint(c.rec.end(), r.first, std::move(q)); }
    j->th = std::thread([j] { pin(cores().fast_not_top); double t = now_ms(); j->t->optimize(false); j->ms = now_ms() - t; j->done = true; }); t_swap.push_back(now_ms() - t0); }
  void apply(Job &j) {
    map_ver++; Tracker &c = *j.t; T4 C = c.T * inv(j.T0); std::unordered_map<int, int> m; for (auto &q : c.merged) { m[q.first] = q.second; n[q.second] += n[q.first]; seen[q.second] += seen[q.first]; alive[q.first] = 0; }
    for (size_t i = 0; i < pos.size(); i++) if (alive[i]) pos[i] = i < j.N0 ? c.pos[i] : C * pos[i];
    for (auto &r : rec) { if (!m.empty()) for (auto &q : r.second.obs) { auto it = m.find(q.dot); if (it != m.end()) q.dot = it->second; } if (r.second.interp) continue; auto it = c.rec.find(r.first); r.second.T = it != c.rec.end() ? it->second.T : C * r.second.T; }
    for (auto &r : rec) if (r.second.interp) r.second.T = interp(rec[r.second.f0].T, rec[r.second.f1].T, r.second.a);
    ba_log.insert(ba_log.end(), c.ba_log.begin(), c.ba_log.end()); T = C * T; if (hasPrev) Tprev = C * Tprev; rays.clear(); epoch++; }
  int n_unsure = 0;
  void drop_unsure() { std::set<int> bad; for (auto &r : rec) if (!r.second.interp && pose_sigma(r.second.T, r.second.obs, r.second.delta) > o.DROP_MM) bad.insert(r.first); n_unsure = bad.size();
    for (auto it = rec.begin(); it != rec.end();) { bool b = it->second.interp ? bad.count(it->second.f0) || bad.count(it->second.f1) : bad.count(it->first) > 0; it = b ? rec.erase(it) : std::next(it); } }
  // After the final cleanup: keep laser points only where several frames agree (a SUPPORT_MM cell hit by >= SUPPORT_FRAMES
  // different frames). Sweeps overlap, so real surface is hit again and again; lines from a moment the pose was off, or
  // background swept once in passing, aren't: they were the hairs / ghost lines around scans.
  // After the scan: every laser line gets a small rigid nudge (rotation about its own centre + shift) so it agrees with the
  // surface all the other lines describe, held near its tracked pose by a prior. Rigid per line: a line's own shape (a
  // flare, a hinge) moves as one piece and can't be flattened; what goes away is the per-frame pose error behind the
  // doubled layers and the ridges along the strokes. The reference: 1 mm cells, local planes from the neighbours (only
  // where the neighbourhood is flat enough to say which way the surface faces).
  struct Surfel { V3 c, n; };
  double refine_shift = 0, refine_rot = 0; int refine_frames = 0;
  void refine_laser() {
    if (o.REFINE_ROUNDS <= 0) return; const double v = 1.0; const int64_t O = 1 << 20; const int BLK = 100;    // time blocks of 100 frames (2 s)
    auto key = [&](int64_t x, int64_t y, int64_t z) { return (uint64_t)(x + O) | (uint64_t)(y + O) << 21 | (uint64_t)(z + O) << 42; };
    auto ck = [&](V3 w) { return key(std::floor(w.x / v), std::floor(w.y / v), std::floor(w.z / v)); };
    vector<std::pair<const int, Rec> *> fr; for (auto &r : rec) if (r.second.L && r.second.L->size() >= 30) fr.push_back(&r);
    vector<T4> T0; for (auto *r : fr) T0.push_back(r->second.T);
    for (int round = 0; round < o.REFINE_ROUNDS; round++) {
      double tR = now_ms(); struct B { int b; V3 s; int n; }; struct Acc { V3 s; double C[6] = {0, 0, 0, 0, 0, 0}; int n = 0; vector<B> bl; };
      std::unordered_map<uint64_t, Acc, KeyHash> cell; cell.reserve(1 << 18);
      for (auto *r : fr) { int b = r->first / BLK; for (auto &p : *r->second.L) { V3 w = r->second.T * p; Acc &a = cell[ck(w)]; V3 q = w - a.s * (a.n ? 1.0 / a.n : 0.0); (void)q;
          a.s = a.s + w; a.C[0] += w.x * w.x; a.C[1] += w.x * w.y; a.C[2] += w.x * w.z; a.C[3] += w.y * w.y; a.C[4] += w.y * w.z; a.C[5] += w.z * w.z; a.n++;
          if (a.bl.empty() || a.bl.back().b != b) a.bl.push_back({b, w, 1}); else { a.bl.back().s = a.bl.back().s + w; a.bl.back().n++; } } }
      std::unordered_map<uint64_t, V3, KeyHash> nrm; nrm.reserve(cell.size());                         // surface direction per cell (from all frames: the direction barely depends on the pose error)
      vector<const std::pair<const uint64_t, Acc> *> cl; cl.reserve(cell.size()); for (auto &kv : cell) cl.push_back(&kv); vector<V3> nv(cl.size()); vector<char> nok(cl.size(), 0);
      par_for((int)cl.size(), std::max(1, (int)std::min<size_t>(8, cores().all.empty() ? std::thread::hardware_concurrency() : cores().all.size())), 2048, [&](int ci, int) { const auto &kv = *cl[ci]; int64_t x = (int64_t)(kv.first & 0x1FFFFF) - O, y = (int64_t)((kv.first >> 21) & 0x1FFFFF) - O, z = (int64_t)((kv.first >> 42) & 0x1FFFFF) - O; Acc t;
        for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) for (int c = -1; c <= 1; c++) { auto it = cell.find(key(x + a, y + b, z + c)); if (it == cell.end()) continue; t.s = t.s + it->second.s; for (int k = 0; k < 6; k++) t.C[k] += it->second.C[k]; t.n += it->second.n; }
        if (t.n < 8) return; V3 m = t.s * (1.0 / t.n); double A[3][3] = {{t.C[0] / t.n - m.x * m.x, t.C[1] / t.n - m.x * m.y, t.C[2] / t.n - m.x * m.z}, {0, t.C[3] / t.n - m.y * m.y, t.C[4] / t.n - m.y * m.z}, {0, 0, t.C[5] / t.n - m.z * m.z}}; A[1][0] = A[0][1]; A[2][0] = A[0][2]; A[2][1] = A[1][2];
        double V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for (int sw = 0; sw < 10; sw++) for (int p = 0; p < 2; p++) for (int q = p + 1; q < 3; q++) { if (std::fabs(A[p][q]) < 1e-12) continue; double th = (A[q][q] - A[p][p]) / (2 * A[p][q]), tt = (th >= 0 ? 1 : -1) / (std::fabs(th) + std::sqrt(th * th + 1)), cs = 1 / std::sqrt(tt * tt + 1), sn = tt * cs;
          for (int k = 0; k < 3; k++) { double a = A[k][p], b = A[k][q]; A[k][p] = cs * a - sn * b; A[k][q] = sn * a + cs * b; } for (int k = 0; k < 3; k++) { double a = A[p][k], b = A[q][k]; A[p][k] = cs * a - sn * b; A[q][k] = sn * a + cs * b; } for (int k = 0; k < 3; k++) { double a = V[k][p], b = V[k][q]; V[k][p] = cs * a - sn * b; V[k][q] = sn * a + cs * b; } }
        int e = 0; for (int k = 1; k < 3; k++) if (A[k][k] < A[e][e]) e = k; double mid = 1e18; for (int k = 0; k < 3; k++) if (k != e) mid = std::min(mid, A[k][k]);
        if (A[e][e] > .5 * mid) return;                                                               // no clear surface direction here (a corner, a rod end)
        nv[ci] = {V[0][e], V[1][e], V[2][e]}; nok[ci] = 1; });
      for (size_t ci = 0; ci < cl.size(); ci++) if (nok[ci]) nrm[cl[ci]->first] = nv[ci];
      double tA = now_ms(); const double sg = o.REFINE_NOISE, sw_ = o.REFINE_ROT_DEG * M_PI / 180, st = o.REFINE_SHIFT_MM, gate = 4 * sg; double tot_s = 0, tot_r = 0; int moved = 0; long used_all = 0; std::mutex sm_;
      const int nth = std::max(1, (int)std::min<size_t>(8, cores().all.empty() ? std::thread::hardware_concurrency() : cores().all.size()));
      par_for((int)fr.size(), nth, 16, [&](int fi, int) { size_t f = fi; Rec &R = fr[f]->second; const int fb = fr[f]->first / BLK; V3 m; vector<V3> W; const size_t stp = std::max<size_t>(1, R.L->size() / 150);   // ~150 points pin a rigid nudge (6 numbers) down plenty
        W.reserve(R.L->size() / stp + 1); for (size_t i = 0; i < R.L->size(); i += stp) { V3 w = R.T * (*R.L)[i]; W.push_back(w); m = m + w; } m = m * (1.0 / W.size()); long used0 = 0;
        // per point: the surface as described by OTHER passes only (frames more than ~2 s away), in its 3x3x3 neighbourhood
        vector<V3> C(W.size()), N(W.size()); vector<char> ok(W.size(), 0);
        for (size_t i = 0; i < W.size(); i++) { uint64_t k0 = ck(W[i]); auto nn = nrm.find(k0); if (nn == nrm.end()) continue; int64_t x = (int64_t)(k0 & 0x1FFFFF) - O, y = (int64_t)((k0 >> 21) & 0x1FFFFF) - O, z = (int64_t)((k0 >> 42) & 0x1FFFFF) - O; V3 s; int n = 0;
          for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) for (int c = -1; c <= 1; c++) { auto it = cell.find(key(x + a, y + b, z + c)); if (it == cell.end()) continue; for (auto &q : it->second.bl) if (std::abs(q.b - fb) > 1) { s = s + q.s; n += q.n; } }
          if (n < 6) continue; C[i] = s * (1.0 / n); N[i] = nn->second; ok[i] = 1; }
        for (int it = 0; it < 2; it++) {
          double H[36] = {}, g[6] = {}; int used = 0;
          for (size_t i = 0; i < W.size(); i++) { if (!ok[i]) continue; const V3 &w = W[i]; double r = dot(N[i], w - C[i]); if (std::fabs(r) > gate) continue;
            V3 a = cross(w - m, N[i]); double J[6] = {a.x, a.y, a.z, N[i].x, N[i].y, N[i].z}, wt = (std::fabs(r) < sg ? 1 : sg / std::fabs(r)) / (sg * sg);
            for (int p = 0; p < 6; p++) { g[p] += wt * J[p] * r; for (int q = 0; q < 6; q++) H[6 * p + q] += wt * J[p] * J[q]; } used++; }
          if (used < 30) break; if (it == 0) used0 = used;
          T4 d = R.T * inv(T0[f]); V3 dw = logm(d.R), dt = (R.T * (inv(T0[f]) * m)) - m;                    // offset from the tracked pose: rotation, and how far m moved
          for (int p = 0; p < 3; p++) { H[7 * p] += 1 / (sw_ * sw_); g[p] += dw[p] / (sw_ * sw_); H[7 * (p + 3)] += 1 / (st * st); g[p + 3] += dt[p] / (st * st); }
          double I[36]; if (!inv6(H, I)) break; double x[6]; for (int p = 0; p < 6; p++) { x[p] = 0; for (int q = 0; q < 6; q++) x[p] -= I[6 * p + q] * g[q]; }
          M3 Rw = expm({x[0], x[1], x[2]}); V3 sh{x[3], x[4], x[5]}; R.T = T4{Rw * R.T.R, Rw * (R.T.t - m) + m + sh}; for (auto &w : W) w = Rw * (w - m) + m + sh; }
        T4 d = R.T * inv(T0[f]); double ar = angle(d.R), as = norm((R.T * (inv(T0[f]) * m)) - m); std::lock_guard<std::mutex> l(sm_); tot_r += ar; tot_s += as; moved++; used_all += used0; });
      printf("  round %d: reference %.0f ms (%zu cells with a direction), solve %.0f ms, %ld points used\n", round, tA - tR, nrm.size(), now_ms() - tA, used_all);
      refine_shift = moved ? tot_s / moved : 0; refine_rot = moved ? tot_r / moved * 180 / M_PI : 0; refine_frames = moved; }
    printf("line refinement: %d lines, mean nudge %.3f mm / %.3f deg\n", refine_frames, refine_shift, refine_rot);
    epoch++; }
  int n_unsupported = 0;
  void drop_unsupported() {
    if (o.SUPPORT_FRAMES <= 1) return; const double v = o.SUPPORT_MM; const int64_t B = 1 << 20; struct C { int last = -1; int n = 0; };
    std::unordered_map<uint64_t, C, KeyHash> cell; cell.reserve(1 << 20); auto key = [&](V3 w) { int64_t x = std::floor(w.x / v), y = std::floor(w.y / v), z = std::floor(w.z / v); return (uint64_t)((x + B) & 0x1FFFFF) | (uint64_t)((y + B) & 0x1FFFFF) << 21 | (uint64_t)((z + B) & 0x1FFFFF) << 42; };
    for (auto &r : rec) if (r.second.L) for (auto &p : *r.second.L) { C &c = cell[key(r.second.T * p)]; if (c.last != r.first) { c.last = r.first; c.n++; } }
    for (auto &r : rec) if (r.second.L) { vector<V3> keep; keep.reserve(r.second.L->size()); for (auto &p : *r.second.L) { if (cell[key(r.second.T * p)].n >= o.SUPPORT_FRAMES) keep.push_back(p); else n_unsupported++; } if (keep.size() != r.second.L->size()) r.second.L = pts(std::move(keep)); } }
  void finish(bool cleanup = true) { double t = now_ms(); if (job) { job->th.join(); apply(*job); t_ba.push_back(job->ms); job.reset(); } double t1 = now_ms();
    if (o.ba && cleanup) { optimize(true); double t2 = now_ms(); if (o.DROP_MM > 0) drop_unsure(); double t3 = now_ms(); refine_laser(); double t4 = now_ms(); drop_unsupported(); double t5 = now_ms();
      printf("cleanup: wait for background solve %.0f ms, final solve %.0f, unsure %.0f, line refinement %.0f, support %.0f\n", t1 - t, t2 - t1, t3 - t2, t4 - t3, t5 - t4); }
    t_final = now_ms() - t; }
};
}  // namespace trk
