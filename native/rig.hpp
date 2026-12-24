// Hardware side of the live scanner: USB cameras, the Nano sync box, recordings played back as cameras, recorder.
// This file: the parts every system shares. Cameras + Nano per system: rig_linux.hpp (V4L2, also Android), rig_win.hpp
// (Media Foundation, COM port), rig_mac.hpp (serial only so far).
#pragma once
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#ifndef _WIN32
#include <unistd.h>
#endif

namespace rig {
using std::string; using std::vector; namespace fs = std::filesystem;
inline double mono_ms() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
inline void sleep_ms(double ms) { if (ms > 0) std::this_thread::sleep_for(std::chrono::microseconds((long long)(ms * 1000))); }
inline string slurp(const string &p) { string s; FILE *f = fopen(p.c_str(), "rb"); if (!f) return s; char b[65536]; size_t n; while ((n = fread(b, 1, sizeof b, f)) > 0) s.append(b, n); fclose(f); return s; }
inline string slurp_head(const string &p, size_t n) { string s(n, 0); FILE *f = fopen(p.c_str(), "rb"); if (!f) return ""; size_t k = fread(s.data(), 1, n, f); fclose(f); s.resize(k); return s; }
inline string word(const string &p) { string s = slurp(p); while (!s.empty() && isspace((unsigned char)s.back())) s.pop_back(); return s; }
inline vector<string> ls(const string &d) { vector<string> v; std::error_code e; for (fs::directory_iterator it(d, e), end; !e && it != end; it.increment(e)) { string n = it->path().filename().string(); if (!n.empty() && n[0] != '.') v.push_back(n); } std::sort(v.begin(), v.end()); return v; }

using Jpeg = std::shared_ptr<const vector<uint8_t>>;
struct Shot { double ts = 0; long seq = 0; Jpeg jpg; };

// Frames of both cameras -> synced pairs, by arrival time. Nothing waits on a slow consumer: beyond `cap` waiting frames the oldest go.
class Pairer {
 public:
  double tol = 10; size_t cap = 30; bool lossless = false; std::atomic<long> dropped{0}, lonely{0};
  void push(int c, Shot s) { std::unique_lock<std::mutex> l(m); if (lossless) cv.wait(l, [&] { return q[c].size() < cap || closed; }); q[c].push_back(std::move(s)); while (q[c].size() > cap) { q[c].pop_front(); dropped++; } cv.notify_all(); }
  // next pair in time order; false on timeout / when closed and empty
  bool pop(Shot &a, Shot &b, int ms) {
    std::unique_lock<std::mutex> l(m); auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    for (;;) { while (!q[0].empty() && !q[1].empty()) { double d = q[0].front().ts - q[1].front().ts; if (std::fabs(d) <= tol) { a = std::move(q[0].front()); b = std::move(q[1].front()); q[0].pop_front(); q[1].pop_front(); cv.notify_all(); return true; } q[d < 0 ? 0 : 1].pop_front(); lonely++; cv.notify_all(); }
      if (closed || cv.wait_until(l, end) == std::cv_status::timeout) return false; } }
  void clear() { std::lock_guard<std::mutex> l(m); q[0].clear(); q[1].clear(); cv.notify_all(); }
  void close() { std::lock_guard<std::mutex> l(m); closed = true; cv.notify_all(); }
  void reopen() { std::lock_guard<std::mutex> l(m); closed = false; q[0].clear(); q[1].clear(); cv.notify_all(); }
  bool finished() { std::lock_guard<std::mutex> l(m); return closed && (q[0].empty() || q[1].empty()); }
 private:
  std::mutex m; std::condition_variable cv; std::deque<Shot> q[2]; bool closed = false; };

struct CamInfo { string node, port, name; };                      // node: how the system opens it; port: physical USB socket (both cameras have the same serial)
}  // namespace rig

#if defined(_WIN32)
#include "rig_win.hpp"
#elif defined(__APPLE__)
#include "rig_mac.hpp"
#else
#include "rig_linux.hpp"
#endif

namespace rig {
// Same folder layout as tools/realscan.py --record, so every PC tool reads phone scans as they are.
class Recorder {
 public:
  string dir; std::atomic<long> n{0}, lost{0}; std::atomic<bool> full{false}; ~Recorder() { stop(); }
  static void own(const string &p) {                              // Android: media_rw, so files show up in the phone's own file manager
#ifdef __linux__
    if (!p.compare(0, 12, "/data/media/")) { [[maybe_unused]] int e = chown(p.c_str(), 1023, 1023); }
#else
    (void)p;
#endif
  }
  static bool mkdirs(const string &p) { std::error_code e; fs::path q; for (const auto &part : fs::path(p)) { q /= part; if (fs::exists(q, e)) continue; if (!fs::create_directory(q, e)) return fs::is_directory(q, e); own(q.string()); } return fs::is_directory(p, e); }
  static double free_gb(const string &p) { std::error_code e; auto s = fs::space(p, e); return e ? 0 : s.available / 1e9; }
  bool start(const string &d, bool interleave, int rate, int exp) {
    stop(); dir = d; n = lost = 0; full = false; quit = false; if (!mkdirs(d + "/raw/A") || !mkdirs(d + "/raw/B")) return false; FILE *m = fopen((d + "/raw/meta.json").c_str(), "w"); if (!m) return false; fprintf(m, "{\"interleave\": %s, \"rate\": %d, \"exp\": %d}", interleave ? "true" : "false", rate, exp); fclose(m); own(d + "/raw/meta.json");
    idx = fopen((d + "/raw/frames.csv").c_str(), "w"); if (!idx) return false; own(d + "/raw/frames.csv"); th = std::thread([this] { trk::pin(trk::cores().all); loop(); }); return true; }
  void push(int c, const Shot &s) { std::lock_guard<std::mutex> l(m); if (!th.joinable() || quit) return; if (q.size() > 600) { lost++; return; } q.push_back({c, s}); cv.notify_one(); }        // ~6 s of both cameras
  void stop() { { std::lock_guard<std::mutex> l(m); quit = true; cv.notify_one(); } if (th.joinable()) th.join(); if (idx) fclose(idx); idx = nullptr; }
 private:
  std::mutex m; std::condition_variable cv; std::deque<std::pair<int, Shot>> q; std::thread th; bool quit = false; FILE *idx = nullptr;
  void loop() { for (long k = 0;; k++) { std::pair<int, Shot> s; { std::unique_lock<std::mutex> l(m); cv.wait(l, [&] { return quit || !q.empty(); }); if (q.empty()) return; s = std::move(q.front()); q.pop_front(); }
      if (k % 200 == 0) full = free_gb(dir) < 2; if (full) { lost++; continue; } char f[40]; snprintf(f, sizeof f, "%07ld.jpg", s.second.seq); string p = dir + "/raw/" + "AB"[s.first] + "/" + f; FILE *h = fopen(p.c_str(), "wb"); auto &j = *s.second.jpg; bool ok = h && fwrite(j.data(), 1, j.size(), h) == j.size(); if (h) ok &= !fclose(h); if (!ok) { lost++; continue; }
      own(p); fprintf(idx, "%c,%ld,%.3f,%s\n", "AB"[s.first], s.second.seq, s.second.ts, f); n++; } } };

// A recording standing in for the cameras (pace <= 0: as fast as the scanner takes them).
class Playback {
 public:
  long total = 0; std::atomic<bool> complete{false}; ~Playback() { stop(); }          // complete: the last run went to the end (not stopped)
  void stop() { on = false; if (th.joinable()) th.join(); }
  bool start(const string &raw, double pace, long limit, std::function<void(int, Shot)> sink, std::function<void()> end) {
    stop(); complete = false;
    struct R { int c; long seq; double ts; string f; }; vector<R> v; FILE *h = fopen((raw + "/frames.csv").c_str(), "r"); if (!h) return false; char c, f[64]; long s; double t; while (fscanf(h, " %c,%ld,%lf,%63s", &c, &s, &t, f) == 4) v.push_back({c == 'B', s, t, f}); fclose(h); if (limit > 0 && v.size() > (size_t)limit * 2) v.resize(limit * 2); total = v.size() / 2; if (v.empty()) return false;
    on = true; th = std::thread([=, this] { trk::pin(trk::cores().all); double t0 = mono_ms(), r = pace > 0 ? 50 / pace : 0, shift = t0 - v[0].ts; for (auto &q : v) { if (!on) break; if (r > 0) sleep_ms(t0 + (q.ts - v[0].ts) * r - mono_ms()); string b = slurp(raw + "/" + "AB"[q.c] + "/" + q.f); if (b.empty()) continue; Shot s; s.ts = q.ts + shift; s.seq = q.seq; s.jpg = std::make_shared<const vector<uint8_t>>(b.begin(), b.end()); sink(q.c, std::move(s)); } complete = on.load(); end(); }); return true; }
 private: std::thread th; std::atomic<bool> on{false}; };
}  // namespace rig
