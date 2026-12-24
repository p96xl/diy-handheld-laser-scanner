// Replays a features file (features.py) through the native tracker: speed, tracking rate, poses, cloud.
//   replay FEATURES.bin CALIB.txt [-n frames] [-o out_dir] [--no-ba] [--no-final] [--undist N] [--fold-guard] [--weak MM] [--prior MM] [--debug] [--relock FRAMES] [--prove3d 0|1] [--all-dots] [--wakelock] [--predict 0|1] [--drop MM] [--async] [--lag FRAMES] [--seed N] [--pace HZ]
//   replay --selftest CALIB.txt        checks the derivatives numerically
#include <cstring>
#include <cstdlib>
#include <ctime>
#ifdef __linux__
#include <sys/prctl.h>
#endif
#include <string>
#include "track.hpp"
using namespace trk;

static void wakelock(bool on) {                              // Android/Linux, root only: no suspend while a live-pace run is going
  FILE *f = fopen(on ? "/sys/power/wake_lock" : "/sys/power/wake_unlock", "w"); bool ok = f && fputs("scanner_replay", f) >= 0; if (f) ok &= !fclose(f); if (on) printf("wake lock: %s\n", ok ? "held" : "not available (needs root)"); }
static double pct(vector<double> v, double p) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); return v[std::min(v.size() - 1, (size_t)(p * v.size()))]; }
static double mean(const vector<double> &v) { double s = 0; for (double x : v) s += x; return v.empty() ? 0 : s / v.size(); }

static int selftest(const char *calib) {
  Calib c; if (!c.load(calib)) return 1; c.set_tilt(.004); double worst = 0;
  for (int k = 0; k < 2; k++) for (V3 X : {V3{30, -40, 420}, V3{-90, 60, 380}, V3{110, 70, 500}}) { V2 p, q, r; double J[6]; if (!project(c.cam[k], X, p, J)) continue; for (int i = 0; i < 3; i++) { V3 a = X, b = X; a[i] += 1e-4; b[i] -= 1e-4; project(c.cam[k], a, q); project(c.cam[k], b, r); worst = std::max({worst, std::fabs((q.x - r.x) / 2e-4 - J[i]), std::fabs((q.y - r.y) / 2e-4 - J[3 + i])}); } }
  printf("projection derivative, worst error %.1e px/mm\n", worst); bool ok = worst < 1e-5;
  Tracker t; t.cal = c; t.delta = .004; std::mt19937 g(1); std::uniform_real_distribution<double> u(-1, 1); vector<Tracker::PO> m; double w[6] = {.1, -.05, .2, 30, -20, 15}; T4 P = step(T4{}, w);
  for (int i = 0; i < 8; i++) { V3 x{100 * u(g), 60 * u(g), 420 + 60 * u(g)}; t.add(P * x); for (int k = 0; k < 2; k++) { V2 px; if (project(c.cam[k], x, px)) m.push_back({(uint8_t)k, i, 0, px}); } }
  double s[6] = {.02, -.015, .01, 6, -5, 4}; T4 Q = step(P, s); double e = t.fit_pose(Q, m, t.cal.cam); double dt = norm(Q.t - P.t), da = angle(tr(Q.R) * P.R); printf("pose fit from 9 mm / 1.5 deg away: rms %.1e px, off by %.1e mm, %.1e rad\n", e, dt, da); ok &= dt < 1e-4 && da < 1e-6;
  for (int k = 0; k < 2; k++) { V2 px{1200, 60}, b; V2 n = c.undist(k, px, 50); V3 d = tr(c.cam[k].R) * (V3{n.x, n.y, 1} * 400. - c.cam[k].t); project(c.cam[k], d, b); V2 n5 = c.undist(k, px, 5); printf("camera %c corner pixel: undistort round trip %.1e px; OpenCV's 5 iterations are %.3f px off there\n", 'A' + k, std::hypot(b.x - px.x, b.y - px.y), 1380 * std::hypot(n5.x - n.x, n5.y - n.y)); ok &= std::hypot(b.x - px.x, b.y - px.y) < 1e-3; }
  puts(ok ? "selftest OK" : "selftest FAILED"); return !ok; }

int main(int ac, char **av) {
  if (ac < 3) return 2; if (!strcmp(av[1], "--selftest")) return selftest(av[2]);
  int lim = 0; std::string out; double pace = 0; bool fin = true, lock = false; Tracker t;
  for (int i = 3; i < ac; i++) { std::string a = av[i]; if (a == "-n") lim = atoi(av[++i]); else if (a == "-o") out = av[++i]; else if (a == "--no-ba") t.o.ba = false; else if (a == "--undist") t.o.undist_iters = atoi(av[++i]); else if (a == "--no-final") fin = false; else if (a == "--lag") { t.o.async = true; t.o.lag = atoi(av[++i]); } else if (a == "--seed") t.rng.seed(atoi(av[++i])); else if (a == "--weak") t.o.WEAK_MM = atof(av[++i]); else if (a == "--prior") t.o.PRIOR_MM = atof(av[++i]); else if (a == "--debug") t.dbg = true; else if (a == "--relock") t.o.RELOCK_GAP = atoi(av[++i]); else if (a == "--prove3d") t.o.PROVE_3D = atoi(av[++i]); else if (a == "--all-dots") t.o.interleave = false; else if (a == "--wakelock") lock = true; else if (a == "--predict") t.o.PREDICT_FIRST = atoi(av[++i]); else if (a == "--drop") t.o.DROP_MM = atof(av[++i]); else if (a == "--async") t.o.async = true; else if (a == "--fold-guard") t.o.fold_guard = true; else if (a == "--pace") pace = atof(av[++i]); else if (a == "--final-rtol") t.o.FINAL_RTOL = atof(av[++i]); else if (a == "--graze") t.o.GRAZE_DEG = atof(av[++i]); else if (a == "--support") t.o.SUPPORT_FRAMES = atoi(av[++i]); else if (a == "--refine") t.o.REFINE_ROUNDS = atoi(av[++i]); else if (a == "--trim") t.o.DOT_TRIM = atof(av[++i]); else if (a == "--refine-prior") { t.o.REFINE_ROT_DEG = atof(av[++i]); t.o.REFINE_SHIFT_MM = atof(av[++i]); } else if (a == "--threads") t.o.FINAL_THREADS = atoi(av[++i]); else { fprintf(stderr, "? %s\n", a.c_str()); return 2; } }
  if (!t.cal.load(av[2])) { puts("bad calibration file"); return 1; }
  FILE *f = fopen(av[1], "rb"); int N; if (!f || fread(&N, 4, 1, f) != 1) { puts("bad features file"); return 1; } if (lim && lim < N) N = lim; vector<Frame> fr(N);
  for (auto &q : fr) { int c[4]; if (fread(&q.mean, 4, 1, f) != 1 || fread(c, 4, 4, f) != 4) return 1; for (int k = 0; k < 2; k++) { q.dots[k].resize(c[k]); if (fread(q.dots[k].data(), 16, c[k], f) != (size_t)c[k]) return 1; } for (int k = 0; k < 2; k++) { q.peaks[k].resize(c[2 + k]); if (fread(q.peaks[k].data(), 8, c[2 + k], f) != (size_t)c[2 + k]) return 1; } } fclose(f);
  FILE *po = out.empty() ? nullptr : fopen((out + "/poses_online.txt").c_str(), "w"); vector<double> lat, wake; 
#ifdef __linux__
  if (pace > 0) prctl(PR_SET_TIMERSLACK, 1000UL);
#endif
    // background jobs on Android get woken ~50 ms late otherwise
  if (lock) wakelock(true); double t0 = now_ms();
  for (int i = 0; i < N; i++) { double due = t0 + i * (pace > 0 ? 1000 / pace : 0); if (pace > 0) { double d = due - now_ms(); if (d > 0) { timespec ts{(time_t)(d / 1000), (long)(std::fmod(d, 1000) * 1e6)}; nanosleep(&ts, nullptr); } wake.push_back(now_ms() - due); }
    double tq = now_ms(); Info in = t.process(fr[i]); if (pace > 0) lat.push_back(now_ms() - due); if (getenv("SLOW") && now_ms() - tq > atof(getenv("SLOW"))) fprintf(stderr, "slow frame %d: %.1f ms how %s ok %d n3d %d match %d dots %zu+%zu map %zu alive %d\n", t.nf, now_ms() - tq, in.how, in.ok, in.n3d, in.match, fr[i].dots[0].size(), fr[i].dots[1].size(), t.pos.size(), t.n_alive());
    if (po && in.dots) { fprintf(po, "%d %d %d %d %.6f", t.nf, in.ok, in.n3d, in.match, in.rms); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) fprintf(po, " %.9f", r == 3 ? double(c == 3) : c == 3 ? t.T.t[r] : t.T.R[r][c]); fputc('\n', po); } }
  if (lock) wakelock(false);
  double wall = now_ms() - t0; if (po) fclose(po); t.finish(fin);
  printf("%d frames in %.2f s; dot frames %d, tracked %d (%.1f%%), jumps rejected %d, laser frames dropped %d, dots confirmed %d (alive %d), laser on plane %ld/%ld\n", N, wall / 1e3, t.n_dotf, t.n_ok, 100. * t.n_ok / std::max(1, t.n_dotf), t.n_jumps, t.n_drop, t.n_conf(), t.n_alive(), t.kept[0], t.kept[1]);
  printf("position step per dot frame: mean %.3f ms, median %.3f, p95 %.3f, worst %.2f | laser points per laser frame: mean %.3f, worst %.2f ms\n", mean(t.t_pose), pct(t.t_pose, .5), pct(t.t_pose, .95), pct(t.t_pose, 1), mean(t.t_laser), pct(t.t_laser, 1));
  printf("drift cleanups while scanning: %zu, mean %.1f ms, worst %.1f ms; final cleanup %.0f ms\n", t.t_ba.size(), mean(t.t_ba), pct(t.t_ba, 1), t.t_final); for (size_t i = t.ba_log.size() > 2 ? t.ba_log.size() - 2 : 0; i < t.ba_log.size(); i++) { auto &b = t.ba_log[i]; printf("  cleanup: %d poses, %d dots, %d obs, %d steps, residual median %.3f -> %.3f px\n", b.poses, b.dots, b.obs, b.iters, b.r0, b.r1); }
  printf("  cleanup time split (all cleanups): linearise %.0f ms, Schur %.0f, solve %.0f, cost+update %.0f\n", t.tm[0], t.tm[1], t.tm[2], t.tm[3]);
  printf("re-locks refused as unproven: %d; dot frames left out at the end: %d\n", t.n_unproven, t.n_unsure); printf("poses found by 3D search:"); for (auto &q : t.reloc) printf(" %d(%d/%d gap %d %.0fmm)", q.f, q.inl, q.n, q.gap, q.mm); puts("");
  if (!t.t_swap.empty()) printf("  cleanup on its own thread: costs the live thread mean %.2f ms, worst %.2f ms each start/finish\n", mean(t.t_swap), pct(t.t_swap, 1));
  if (!lat.empty()) { int late = 0; for (double x : lat) late += x > 1000 / pace; printf("paced at %.0f Hz: ready after %.2f ms typical, %.2f p95, %.1f worst; later than one frame: %d of %zu (woken up late by the system: %.2f typical, %.2f p95, %.1f worst)\n", pace, pct(lat, .5), pct(lat, .95), pct(lat, 1), late, lat.size(), pct(wake, .5), pct(wake, .95), pct(wake, 1)); }
  if (!out.empty()) { FILE *h = fopen((out + "/sigma.txt").c_str(), "w"); if (h) { for (auto &r : t.rec) if (!r.second.interp) { std::set<int> d; for (auto &q : r.second.obs) d.insert(q.dot); fprintf(h, "%d %.4f %zu %zu\n", r.first, t.pose_sigma(r.second.T, r.second.obs, r.second.delta), d.size(), r.second.obs.size()); } fclose(h); } }
  if (!out.empty()) { FILE *fid = fopen((out + "/cloud_fid.i32").c_str(), "wb"), *c = fopen((out + "/cloud_raw.f32").c_str(), "wb"), *p = fopen((out + "/poses_final.txt").c_str(), "w"), *d = fopen((out + "/dots.txt").c_str(), "w"); if (!c || !p || !d) return 1;
    for (auto &r : t.rec) { fprintf(p, "%d", r.first); for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) fprintf(p, " %.9f", i == 3 ? double(j == 3) : j == 3 ? r.second.T.t[i] : r.second.T.R[i][j]); fputc('\n', p); if (r.second.L) for (auto &x : *r.second.L) { V3 w = r.second.T * x; float q[3] = {(float)w.x, (float)w.y, (float)w.z}; fwrite(q, 4, 3, c); float rq[3] = {(float)x.x, (float)x.y, (float)x.z}; int f = r.first; fwrite(&f, 4, 1, fid); fwrite(rq, 4, 3, fid); } }
    for (size_t i = 0; i < t.pos.size(); i++) if (t.conf(i)) fprintf(d, "%.5f %.5f %.5f %d %d\n", t.pos[i].x, t.pos[i].y, t.pos[i].z, t.n[i], t.seen[i]); fclose(c); fclose(p); fclose(d); fclose(fid); }
  return 0; }
