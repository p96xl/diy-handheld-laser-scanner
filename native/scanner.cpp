// The live scanner: two USB cameras + Nano -> dots, pose, laser cloud, recording, and a web page to run it from.
// Phone (root), Pi or PC. Tracking: track.hpp, images: img.hpp, hardware: rig.hpp, page: www/ + scansim/live_static.
//   scanner --calib CALIB.txt --www DIR [--scans DIR] [--port 8765] [--lan] [--rate 50] [--exp 9] [--swap] [--free]
//   --lan: serve the page to other devices too (iPad, PC). Off by default: anyone on the network could then run the lasers.
//   scanner ... --replay RAW_DIR [--pace HZ | --pace 0] [-n PAIRS] [--record] [--exit]     a recording instead of the cameras
//   scanner --probe [--free]     5 s hardware check: cameras, Nano, trigger, frame rates, then a verdict (no page, no calibration needed)
// Linux / Android: rig_linux.hpp. Windows: rig_win.hpp (work in progress). macOS: rig_mac.hpp (Nano only so far).
#ifdef _WIN32
#define NOMINMAX                                         // keep std::min / std::max usable
#undef _WIN32_WINNT
#define _WIN32_WINNT 0x0A00                              // Windows 10 APIs
#endif
#include <csignal>
#include <set>
#ifdef _WIN32                                            // sockets: Winsock on Windows, BSD sockets elsewhere
#include <winsock2.h>
#include <ws2tcpip.h>
using sock_t = SOCKET; static const sock_t NO_SOCK = INVALID_SOCKET; static void sock_close(sock_t s) { closesocket(s); }
static void sock_timeout(sock_t s, int sec) { DWORD ms = sec * 1000; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (const char *)&ms, sizeof ms); setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, (const char *)&ms, sizeof ms); }
static const int SEND_FLAGS = 0;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
using sock_t = int; static const sock_t NO_SOCK = -1; static void sock_close(sock_t s) { close(s); }
static void sock_timeout(sock_t s, int sec) { timeval tv{sec, 0}; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv); setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv); }
#ifdef MSG_NOSIGNAL
static const int SEND_FLAGS = MSG_NOSIGNAL;
#else
static const int SEND_FLAGS = 0;                         // macOS: SIGPIPE is ignored instead
#endif
#endif
#ifdef __linux__
#include <sys/prctl.h>
#include <ucontext.h>
#endif
#include "img.hpp"
#include "rig.hpp"
#include "export.hpp"
#ifdef HAVE_CALIB
#include "calib.hpp"                                    // calibration in the app (OpenCV); not in the Windows / Mac builds yet
#endif
using std::string; using std::vector; using trk::T4; using trk::V3; using rig::mono_ms;

static std::atomic<bool> g_quit{false};
static V3 disp(V3 p) { return {p.x, p.z, -p.y}; }                       // our world (x right, y down, z forward) -> viewer (z up)

// ---------------------------------------------------------------- what the viewer draws: voxels + how often each was seen
class Coverage {
 public:
  static constexpr int LV[4] = {1, 3, 6, 12}; const float v; explicit Coverage(float voxel) : v(voxel) { th = std::thread([this] { trk::pin(trk::cores().all); loop(); }); } ~Coverage() { { std::lock_guard<std::mutex> l(qm); quit = true; } cv.notify_one(); th.join(); }
  struct Job { bool rebuild = false; int epoch = 0; vector<std::pair<T4, trk::Pts>> f; };
  void put(Job j) { std::lock_guard<std::mutex> l(qm); if (j.rebuild) q.clear(); q.push_back(std::move(j)); cv.notify_one(); }           // a rebuild holds everything so far: older jobs are moot
  int epoch() { std::lock_guard<std::mutex> l(m); return d.epoch; } size_t size() { std::lock_guard<std::mutex> l(m); return d.pos.size() / 3; } size_t good() { std::lock_guard<std::mutex> l(m); return d.good; }
  string voxels(size_t since) { std::lock_guard<std::mutex> l(m); size_t n = d.pos.size() / 3; since = std::min(since, n); return pack(n - since, d.pos.data() + 3 * since, (n - since) * 12); }
  string levels(size_t since) { std::lock_guard<std::mutex> l(m); size_t n = d.log.size() / 2; since = std::min(since, n); return pack(n - since, d.log.data() + 2 * since, (n - since) * 8); }
  void drain() { std::unique_lock<std::mutex> l(qm); idle.wait(l, [&] { return q.empty() && !busy; }); }
 private:
  struct Data { std::unordered_map<uint64_t, uint32_t, KeyHash> ix; vector<float> pos; vector<uint32_t> cnt, log; vector<int> last; size_t good = 0; int epoch = 0, look = 0; } d;
  std::mutex m, qm; std::condition_variable cv, idle; std::deque<Job> q; bool quit = false, busy = false; std::thread th;
  static string pack(uint32_t n, const void *p, size_t b) { string s((char *)&n, 4); s.append((const char *)p, b); return s; }
  void add(Data &d, const T4 &T, const vector<V3> &L) { d.look++; for (auto &x : L) { V3 p = disp(T * x); int64_t a = std::floor(p.x / v), b = std::floor(p.y / v), c = std::floor(p.z / v); if (std::abs(a) >= 1 << 20 || std::abs(b) >= 1 << 20 || std::abs(c) >= 1 << 20) continue;
      uint64_t k = (uint64_t)(a & 0x1fffff) | (uint64_t)(b & 0x1fffff) << 21 | (uint64_t)(c & 0x1fffff) << 42; auto it = d.ix.try_emplace(k, d.cnt.size()); uint32_t i = it.first->second; if (it.second) { d.pos.insert(d.pos.end(), {float((a + .5) * v), float((b + .5) * v), float((c + .5) * v)}); d.cnt.push_back(0); d.last.push_back(0); }
      if (d.last[i] == d.look) continue; d.last[i] = d.look; int n = ++d.cnt[i]; for (int l = 1; l < 4; l++) if (n == LV[l]) { d.log.push_back(i); d.log.push_back(l + 1); if (l == 1) d.good++; } } }          // one "look" per frame
  void loop() { for (;;) { Job j; { std::unique_lock<std::mutex> l(qm); busy = false; idle.notify_all(); cv.wait(l, [&] { return quit || !q.empty(); }); if (quit) return; j = std::move(q.front()); q.pop_front(); busy = true; }
      if (j.rebuild) { Data n; n.epoch = j.epoch; for (auto &f : j.f) add(n, f.first, *f.second); std::lock_guard<std::mutex> l(m); d = std::move(n); } else { std::lock_guard<std::mutex> l(m); for (auto &f : j.f) add(d, f.first, *f.second); } } } };

// ---------------------------------------------------------------- web server (small, one thread per request)
static string unescape(const string &s) { string o; for (size_t i = 0; i < s.size(); i++) { if (s[i] == '%' && i + 2 < s.size() && isxdigit((unsigned char)s[i + 1]) && isxdigit((unsigned char)s[i + 2])) { o += (char)std::stoi(s.substr(i + 1, 2), nullptr, 16); i += 2; } else o += s[i] == '+' ? ' ' : s[i]; } return o; }   // %3A -> ':' (the page encodes names)
struct Req { string method, path; std::unordered_map<string, string> q; bool own = false; }; struct Res { int code = 200; string type = "application/json", body; };
class Web {
 public:
  std::function<Res(const Req &)> handle; bool binary = false;      // binary: the phone app's channel (one long-lived connection, framed answers, no HTTP)
  bool start(int port, bool lan) {
#ifdef _WIN32
    WSADATA w; if (WSAStartup(MAKEWORD(2, 2), &w)) return false;
#endif
    fd = socket(AF_INET, SOCK_STREAM, 0); if (fd == NO_SOCK) return false; int y = 1; setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, (const char *)&y, sizeof y); sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = htonl(lan ? INADDR_ANY : INADDR_LOOPBACK); if (bind(fd, (sockaddr *)&a, sizeof a) || listen(fd, 32)) return false;
    std::thread([this] { trk::pin(trk::cores().all); while (!g_quit) { sock_t c =
#ifdef __linux__
        accept4(fd, nullptr, nullptr, SOCK_CLOEXEC);      // not accept(): Android's app sandbox only allows accept4
#else
        accept(fd, nullptr, nullptr);
#endif
       if (c == NO_SOCK) { rig::sleep_ms(20); continue; } if (active >= 32) { sock_close(c); continue; } active++; std::thread([this, c] { if (binary) serve_bin(c); else serve(c); sock_close(c); active--; }).detach(); } }).detach(); return true; }
 private:
  sock_t fd = NO_SOCK; std::atomic<int> active{0};
  // App channel: requests are lines "GET /status" / "POST /cmd?do=start&v=", answers are frames
  // [u32 code][u32 type length][type][u32 body length][body] (little endian). Same handlers as the web page.
  void serve_bin(sock_t c) { int y = 1; setsockopt(c, IPPROTO_TCP, TCP_NODELAY, (const char *)&y, sizeof y); string buf; char b[4096];
    for (;;) { size_t e; while ((e = buf.find('\n')) == string::npos) { int n = (int)recv(c, b, sizeof b, 0); if (n <= 0 || buf.size() > 16384) return; buf.append(b, n); }
      string line = buf.substr(0, e); buf.erase(0, e + 1); if (!line.empty() && line.back() == '\r') line.pop_back(); size_t sp = line.find(' '); if (sp == string::npos) return;
      Req r; r.method = line.substr(0, sp); r.own = true; string u = line.substr(sp + 1); size_t k = u.find('?'); r.path = u.substr(0, k);
      while (k != string::npos) { size_t n = u.find('&', k + 1); string p = u.substr(k + 1, n == string::npos ? n : n - k - 1); size_t q = p.find('='); if (q != string::npos) r.q[p.substr(0, q)] = unescape(p.substr(q + 1)); k = n; }
      Res o = handle(r); string out; auto u32 = [&](uint32_t v) { out.append((const char *)&v, 4); }; u32(o.code); u32(o.type.size()); out += o.type; u32(o.body.size()); out += o.body;
      for (size_t i = 0; i < out.size();) { int w = (int)send(c, out.data() + i, (int)(out.size() - i), SEND_FLAGS); if (w <= 0) return; i += w; } } }
  void serve(sock_t c) { sock_timeout(c, 10); int y = 1; setsockopt(c, IPPROTO_TCP, TCP_NODELAY, (const char *)&y, sizeof y); string s; char b[4096];
    while (s.find("\r\n\r\n") == string::npos) { int n = (int)recv(c, b, sizeof b, 0); if (n <= 0 || s.size() > 16384) return; s.append(b, n); }
    Req r; size_t a = s.find(' '), e = s.find(' ', a + 1); if (a == string::npos || e == string::npos) return; r.method = s.substr(0, a); string u = s.substr(a + 1, e - a - 1); size_t k = u.find('?'); r.path = u.substr(0, k); while (k != string::npos) { size_t n = u.find('&', k + 1); string p = u.substr(k + 1, n == string::npos ? n : n - k - 1); size_t q = p.find('='); if (q != string::npos) r.q[p.substr(0, q)] = unescape(p.substr(q + 1)); k = n; }
    string low = s; for (auto &ch : low) ch = tolower((unsigned char)ch); r.own = low.find("\r\nx-scanner:") != string::npos;      // custom header: another website open in the browser can't send it
    Res o = handle(r); char h[256]; int n = snprintf(h, sizeof h, "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n", o.code, o.code == 200 ? "OK" : "Error", o.type.c_str(), o.body.size()); string out(h, n); out += o.body;
    for (size_t i = 0; i < out.size();) { int w = (int)send(c, out.data() + i, (int)(out.size() - i), SEND_FLAGS); if (w <= 0) return; i += w; } } };

static string esc(const string &s) { string o; for (char c : s) { if (c == '"' || c == '\\') o += '\\'; o += (unsigned char)c < 32 ? ' ' : c; } return o; }

// ---------------------------------------------------------------- the scanner
struct Args { string calib, www, scans = "scans", replay, exports; int port = 8765, rate = 50, exp = 9; bool swap = false, free = false, record = false, exit = false, lan = false; double pace = 50; long n = 0; };

class Scanner {
 public:
  explicit Scanner(const Args &a) : a(a), cov(2) {}
  int run() {
    calibrated = cal.load(a.calib.c_str()); if (!calibrated) printf("no calibration yet (%s): scanning is off until the rig is calibrated\n", a.calib.c_str());
    expo = a.exp; if (calibrated) for (int c = 0; c < 2; c++) im[c].calibrate(cal, c); swap = a.swap || rig::word(a.scans + "/swap") == "1";
    ctl.handle = web.handle = [this](const Req &r) { return answer(r); }; ctl.binary = true; if (!ctl.start(a.port + 1, false)) fprintf(stderr, "app channel port %d is in use\n", a.port + 1);       // the phone app's channel (this device only)
    if (!web.start(a.port, a.lan)) { fprintf(stderr, "port %d is in use\n", a.port); return 1; }
    printf(a.lan ? "open http://localhost:%d (or this device's address from an iPad / PC: anyone on this network can)\n" : "open http://localhost:%d (this device only; --lan for other devices)\n", a.port); helper = std::thread([this] { trk::pin(trk::cores().fast_not_top, -10); work_b(); }); trk::pin(trk::cores().fast, -10); pairs.tol = 500. / a.rate;   // camera A + tracking on the fast cores (not the slow power-saving ones), camera B too
    if (!a.replay.empty()) { src = a.replay; src_pace = a.pace; pairs.lossless = a.pace <= 0; pairs.cap = a.pace <= 0 ? 8 : 30; begin(); if (!play.start(a.replay, a.pace, a.n, [this](int c, rig::Shot s) { got(c, std::move(s)); }, [this] { pairs.close(); })) { fprintf(stderr, "no recording in %s\n", a.replay.c_str()); g_quit = true; } } else { usb_rest(); puts("cameras + Nano asleep until the scan page is opened"); }
    double next = 0, next_l = 0; while (!g_quit) { command(); rig::Shot s[2]; if (pairs.pop(s[0], s[1], 100)) frame(s); else if (playing() && state == SCAN && pairs.finished()) { end(); if (a.exit) break; }
      if (mono_ms() > next) { next = mono_ms() + 500; health(); } if (state == SCAN && mono_ms() > next_l) { next_l = mono_ms() + 250; laser_tick(); } }
    if (state == SCAN) end(); if (a.replay.empty()) rest(); wakelock(false); { std::lock_guard<std::mutex> l(hm); hjob = -2; } hcv.notify_all(); helper.join(); return 0; }

  // ---- replay of a saved scan (from Past scans): its recorded images go through everything exactly like the cameras' did
  string src, src_name; double src_pace = 50;                                               // src: recording being played (startup --replay or a replay from the page)
  bool playing() const { return !src.empty(); }
  void replay(const string &name, double pace) {
    if (!a.replay.empty() || playing() || state == SCAN || state == FINISH || !scan_name(name)) return; string raw = a.scans + "/" + name + "/raw";
    if (rig::slurp_head(raw + "/frames.csv", 8).empty()) return; rest(); src_pace = pace; src = raw; { std::lock_guard<std::mutex> l(sm); src_name = name; } pairs.reopen(); pairs.lossless = pace <= 0; pairs.cap = pace <= 0 ? 8 : 30; begin(); printf("replaying %s\n", name.c_str());
    if (!play.start(raw, pace, 0, [this](int c, rig::Shot s) { got(c, std::move(s)); }, [this] { pairs.close(); })) { src.clear(); std::lock_guard<std::mutex> l(sm); src_name.clear(); state = IDLE; } }

  // ---- battery: the rig only runs while someone looks at the scan page (or a scan runs)
  std::atomic<double> seen{-1e9}; bool asleep = true; bool locked = false; static constexpr int IDLE_HZ = 10; static constexpr double IDLE_MS = 20000;
  void wakelock(bool on) { if (on == locked) return; locked = on; if (FILE *h = fopen(on ? "/sys/power/wake_lock" : "/sys/power/wake_unlock", "w")) { fputs("laser_scanner", h); fclose(h); } }   // Android, root: no sleep while scanning
  void rest() {                                                       // Nano stopped + closed, camera streams off: the USB devices can suspend
    if (nano.ok()) { nano.cmd("m0"); nano.cmd("s"); } nano.close_(); for (auto &c : cam) c.reset(); pairs.clear(); trig = false; usb_rest(); asleep = true; }
  static void usb_rest() {                                            // let the rig's USB devices + their hub suspend (Android leaves devices without a driver "on")
    auto put = [](const string &d) { if (FILE *h = fopen(("/sys/bus/usb/devices/" + d + "/power/control").c_str(), "w")) { fputs("auto", h); fclose(h); } };
    std::set<string> hubs; for (auto &n : rig::ls("/sys/bus/usb/devices")) { string d = "/sys/bus/usb/devices/" + n, v = rig::word(d + "/idVendor"); if (v != "0c45" && v != "1a86") continue; put(n); size_t k = n.rfind('.'); if (k != string::npos) hubs.insert(n.substr(0, k)); }
    for (auto &h : hubs) for (auto &n : rig::ls("/sys/bus/usb/devices")) if (n == h || !n.compare(0, h.size() + 1, h + ".")) put(n); }

 private:
  enum State { IDLE, SCAN, FINISH, DONE }; Args a; trk::Calib cal; img::Image im[2]; Coverage cov; Web web, ctl; rig::Pairer pairs; std::unique_ptr<rig::Cam> cam[2]; rig::Nano nano; rig::Recorder rec; rig::Playback play; std::unique_ptr<trk::Tracker> tr; std::atomic<int> state{IDLE}; std::atomic<bool> swap{false}; std::atomic<int> expo{9}; bool trig = false, lasers_on = false, preview = false, calibrated = false;
  std::mutex pm; rig::Jpeg shown[2]; std::mutex cm; std::deque<std::pair<string, string>> cmds;
  // numbers for the page
  std::mutex sm; struct { bool ok = false; int lost_for = 0, matches = 0, frame = 0, n_ok = 0, n_dotf = 0, dist = -1, epoch = 0, dots[2] = {}; double speed = 0, fps = 0; T4 T; V3 c{0, 400, 0}; bool ready = false; string dotbuf; vector<std::pair<string, bool>> msg; string saved; double temp = 0; int batt = -1; } s;
  V3 look; int look_f = -1, epoch = 0; long nrate = 0, skipped = 0; double trate = 0; vector<double> t_img, t_trk, t_lat; double t_start = 0, still_since = 0; int cam_retry = 0;

  // second core for camera B's image, so both images of a pair run at once
  std::thread helper; std::mutex hm; std::condition_variable hcv; int hjob = -1; bool hok = false; const rig::Jpeg *hjpg = nullptr;
  void work_b() { for (;;) { int j; { std::unique_lock<std::mutex> l(hm); hcv.wait(l, [&] { return hjob != -1; }); j = hjob; } if (j == -2) return; bool ok = true; if (j == 0) { if ((ok = im[1].decode((*hjpg)->data(), (*hjpg)->size()))) im[1].find_dots(); } else im[1].find_laser(); { std::lock_guard<std::mutex> l(hm); hok = ok; hjob = -1; } hcv.notify_all(); } }
  bool both(int j, const rig::Shot *f) { { std::lock_guard<std::mutex> l(hm); hjpg = f ? &f[1].jpg : nullptr; hjob = j; } hcv.notify_all(); bool ok = true; if (j == 0) { if ((ok = im[0].decode(f[0].jpg->data(), f[0].jpg->size()))) im[0].find_dots(); } else im[0].find_laser(); std::unique_lock<std::mutex> l(hm); hcv.wait(l, [&] { return hjob == -1; }); return ok && hok; }

  void got(int phys, rig::Shot f) { if (state == FINISH && !playing()) return;      // the scan has ended: frames during the final cleanup aren't wanted (they were counted as skipped)
    int c = swap && !playing() ? 1 - phys : phys; { std::lock_guard<std::mutex> l(pm); shown[c] = f.jpg; } if (state == SCAN && rec_on) rec.push(c, f); pairs.push(c, std::move(f)); }
  std::atomic<bool> rec_on{false};

  void connect() {
    for (auto &c : cam) c.reset(); pairs.clear(); cam_err.clear(); auto v = rig::find_cams(); if (!a.free && !nano.ok()) nano.open_(); trig = nano.ok();
    if (trig) { nano.cmd("s"); nano.cmd("r" + std::to_string(state == SCAN ? a.rate : IDLE_HZ)); nano.cmd("w0"); nano.cmd("x1"); nano.cmd("m0"); nano.cmd(preview ? "l1" : "l0"); nano.cmd("i0"); }      // ready: rings only while the Cameras view is open
    if (v.size() > 2) cam_err = std::to_string(v.size()) + " USB cameras found, using the first two"; for (size_t i = 0; i < v.size() && i < 2; i++) { cam[i] = std::make_unique<rig::Cam>(); cam[i]->info = v[i]; int k = i; cam[i]->sink = [this, k](rig::Shot f) { got(k, std::move(f)); }; bool ok = cam[i]->start(trig ? 120 : 30, a.exp, trig); printf("camera %zu: %s on USB %s: %s%s%s\n", i, v[i].node.c_str(), v[i].port.c_str(), ok ? "running" : cam[i]->error.c_str(), cam[i]->notes.empty() ? "" : " | ", cam[i]->notes.c_str()); }      // triggered: must be the 120 fps mode, at 30 they take every 2nd pulse
    if (trig) nano_i2 = nano.cmd("?").find("patterns i2") != string::npos; printf("Nano: %s%s\n", trig ? nano.banner.substr(0, 40).c_str() : nano.error.c_str(), trig ? (nano_i2 ? " (LED/laser/laser pattern available)" : " (older firmware: LED/laser only)") : ""); if (trig) nano.cmd("g"); still_since = mono_ms(); pairs.clear(); pairs.dropped = pairs.lonely = 0;
    if (calibrating) { for (auto &c : cam) if (c) c->exposure(cal_exp); if (trig) nano.cmd("l0"); }
    if (lchk && trig) { nano.cmd("i0"); nano.cmd("l0"); nano.cmd(lchk == 'A' ? "m3" : "m4"); nano.cmd("r20"); } }      // woke up during a laser check      // woke up mid-calibration: its settings again      // frames that piled up while starting aren't "skipped"
  string cam_err;

  void begin() {
    // scanning needs a calibration (a replay may run uncalibrated: no harm)
    if (state == SCAN || (!calibrated && !playing())) return; tr = std::make_unique<trk::Tracker>(); tr->cal = cal; tr->o.async = true; tr->o.interleave = playing() ? rig::slurp(src + "/meta.json").find("\"interleave\": false") == string::npos : trig; epoch = 0; look_f = -1; nrate = skipped = 0; t_img.clear(); t_trk.clear(); t_lat.clear(); Coverage::Job j; j.rebuild = true; cov.put(j);
    lchk = 0; wakelock(true); if (nano.ok()) { nano.cmd("r" + std::to_string(a.rate)); nano.cmd("l1"); cur_i = 1; cur_m = lmode == "detail" ? 2 : 1; nano.cmd("i1"); nano.cmd("m" + std::to_string(cur_m)); nano.cmd("g"); lasers_on = true; } seenv.clear(); revisit = 0; mode_since = steady_since = -1; t_mode[0] = t_mode[1] = 0; last_tick = mono_ms(); speed_ok = cur_m == 2 ? 35 : 120; pairs.clear(); pairs.dropped = pairs.lonely = 0;
    { std::lock_guard<std::mutex> l(sm); s.ok = false; s.lost_for = s.matches = s.frame = s.n_ok = s.n_dotf = 0; s.dist = -1; s.epoch = 0; s.saved.clear(); s.dotbuf.clear(); s.T = {}; }
    time_t now = time(nullptr); char d[64]; strftime(d, sizeof d, "/scan_%Y%m%d_%H%M%S", localtime(&now)); dir = a.scans + d; rec_on = (!playing() || a.record) && rec.start(dir, tr->o.interleave, a.rate, a.exp); rec_fail = (!playing() || a.record) && !rec_on; t_start = mono_ms(); state = SCAN; printf("scan started%s\n", rec_on ? (" -> " + dir).c_str() : ""); }
  // ---- fast / detail lasers. Fast: both lasers in every laser frame (2 lines per frame: big areas twice as fast).
  // Detail: one laser at a time (no line mix-ups at the crossing) and a slower speed target (~1 mm between lines) for
  // holes and edges. Auto: fast while painting new surface, detail when the lines land where many lines already were.
  // Pattern: LED, laser, laser (2 of 3 frames are laser frames) while tracking is steady and the firmware has it.
  string lmode = "auto"; int cur_m = -1, cur_i = -1; bool nano_i2 = false; std::atomic<int> speed_ok{120}; double revisit = 0, mode_since = -1, steady_since = -1, t_mode[2] = {0, 0}, last_tick = 0;
  struct Seen { int last = -1; uint16_t n = 0; }; std::unordered_map<uint64_t, Seen, KeyHash> seenv;
  void note_lines(bool dots, bool ok) {
    double now = mono_ms(); if (dots) { if (ok) { if (steady_since < 0) steady_since = now; } else steady_since = -1; }      // only dot frames say whether tracking holds
    for (int f : tr->placed) { auto it = tr->rec.find(f); if (it == tr->rec.end() || !it->second.L || it->second.L->empty()) continue; int hit = 0, tot = 0;
      for (size_t i = 0; i < it->second.L->size(); i += 4) { V3 w = it->second.T * (*it->second.L)[i]; int64_t x = std::floor(w.x / 3), y = std::floor(w.y / 3), z = std::floor(w.z / 3); uint64_t k = (uint64_t)((x + (1 << 20)) & 0x1FFFFF) | (uint64_t)((y + (1 << 20)) & 0x1FFFFF) << 21 | (uint64_t)((z + (1 << 20)) & 0x1FFFFF) << 42;
        Seen &c = seenv[k]; tot++; hit += c.n >= 6; if (c.last != f) { c.last = f; if (c.n < 65000) c.n++; } }
      if (tot) revisit += .08 * ((double)hit / tot - revisit); } }
  void laser_tick() {
    double now = mono_ms(); if (cur_m == 1 || cur_m == 2) t_mode[cur_m - 1] += now - last_tick; last_tick = now; if (!nano.ok() || playing() || !lasers_on) return;
    int m = cur_m; if (lmode == "fast") m = 1; else if (lmode == "detail") m = 2;
    else if (mode_since < 0 || now - mode_since > 1500) m = cur_m == 2 ? (revisit < .35 ? 1 : 2) : (revisit > .6 ? 2 : 1);           // hysteresis + at least 1.5 s per mode
    int i = nano_i2 && steady_since > 0 && now - steady_since > 2000 ? 2 : 1;                                                              // shaky tracking: back to a dot frame every other frame
    if (m != cur_m) { nano.cmd("m" + std::to_string(m)); cur_m = m; mode_since = now; speed_ok = m == 2 ? 35 : 120; printf("lasers: %s (revisit %.0f%%)\n", m == 1 ? "fast, both" : "detail, one at a time", 100 * revisit); }
    if (i != cur_i) { nano.cmd("i" + std::to_string(i)); cur_i = i; } }
  // ---- laser check: one laser at a time on a flat wall; live line width, brightness and how flat the wall measures
  char lchk = 0; std::unique_ptr<trk::Tracker> ltr; std::mutex lm; double lc_t = 0;
  struct LC { float w[2] = {0, 0}, pk[2] = {0, 0}, clip[2] = {0, 0}, rows[2] = {0, 0}, flat = 0, dist = 0, best = 0; int n = 0; vector<float> hist; } lc;
  void laser_check(char which) {
    lchk = which; { std::lock_guard<std::mutex> l(lm); lc = LC(); } ltr.reset();
    if (which) { ltr = std::make_unique<trk::Tracker>(); ltr->cal = cal; ltr->o.GRAZE_DEG = 0; ltr->o.PLANE_FIT_PTS = 1 << 30; }           // plain triangulation: no plane filter, no streak filter
    if (nano.ok()) { if (which) { nano.cmd("i0"); nano.cmd("l0"); nano.cmd(which == 'A' ? "m3" : "m4"); nano.cmd("r20"); } else { nano.cmd("m0"); nano.cmd(preview ? "l1" : "l0"); nano.cmd("r" + std::to_string(IDLE_HZ)); } }
    printf("laser check: %s\n", which ? (which == 'A' ? "laser A" : "laser B") : "off"); }
  void laser_check_frame(rig::Shot *f) {
    if (!both(0, f)) return; both(1, nullptr); float w[2] = {0, 0}, pk[2] = {0, 0}, cl[2] = {0, 0}, rows[2] = {0, 0};
    for (int c = 0; c < 2; c++) { vector<float> ws; vector<int> ps; int clip = 0; im[c].laser_widths(ws, ps, clip); rows[c] = ws.size(); if (ws.size() < 20) continue;
      std::nth_element(ws.begin(), ws.begin() + ws.size() / 2, ws.end()); w[c] = ws[ws.size() / 2]; std::nth_element(ps.begin(), ps.begin() + ps.size() / 2, ps.end()); pk[c] = ps[ps.size() / 2]; cl[c] = (float)clip / ws.size(); }
    trk::Frame fr; for (int c = 0; c < 2; c++) fr.peaks[c] = im[c].peaks; vector<V3> L = ltr ? ltr->laser_rig(fr) : vector<V3>{}; float flat = 0, dist = 0;
    if (L.size() >= 40) {                                                                       // the wall: points of one laser line lie on a line in 3D; scatter around that line = precision
      for (int it = 0; it < 2; it++) { V3 m; for (auto &p : L) m = m + p; m = m * (1.0 / L.size()); double C[3][3] = {}; for (auto &p : L) { V3 e = p - m; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C[i][j] += e[i] * e[j]; }
        V3 d{1, 0, 0}; for (int k = 0; k < 30; k++) { V3 nd{C[0][0] * d.x + C[0][1] * d.y + C[0][2] * d.z, C[1][0] * d.x + C[1][1] * d.y + C[1][2] * d.z, C[2][0] * d.x + C[2][1] * d.y + C[2][2] * d.z}; d = nd * (1 / trk::norm(nd)); }
        vector<double> r; for (auto &p : L) { V3 e = p - m; r.push_back(trk::norm(e - d * trk::dot(e, d))); } vector<double> s = r; std::sort(s.begin(), s.end()); double med = s[s.size() / 2];
        if (it == 0) { vector<V3> k; for (size_t i = 0; i < L.size(); i++) if (r[i] < 4 * med + .3) k.push_back(L[i]); if (k.size() >= 40) L = k; } else { double q = 0; for (double x : r) q += x * x; flat = std::sqrt(q / r.size()); dist = trk::norm(m); } } }
    std::lock_guard<std::mutex> l(lm); auto ema = [&](float &a, float b) { a = lc.n ? a + .25f * (b - a) : b; };
    for (int c = 0; c < 2; c++) { if (w[c] > 0) ema(lc.w[c], w[c]); ema(lc.pk[c], pk[c]); ema(lc.clip[c], cl[c]); lc.rows[c] = rows[c]; } if (flat > 0) { ema(lc.flat, flat); ema(lc.dist, dist); } lc.n++;
    double now = mono_ms(); if (now - lc_t > 250 && lc.w[0] > 0) { lc_t = now; float v = (lc.w[0] + (lc.w[1] > 0 ? lc.w[1] : lc.w[0])) / 2; lc.hist.push_back(v); if (lc.hist.size() > 240) lc.hist.erase(lc.hist.begin()); if (lc.hist.size() > 4 && (lc.best == 0 || v < lc.best)) lc.best = v; } }
  string laser_check_json() {
    std::lock_guard<std::mutex> l(lm); char b[400]; double f = cal.f > 0 ? cal.f : 1; string o; snprintf(b, sizeof b, "{\"laser\":\"%c\",\"frames\":%d,\"flat_mm\":%.4f,\"dist_mm\":%.0f,\"best_px\":%.2f,\"cams\":[", lchk ? lchk : '-', lc.n, lc.flat, lc.dist, lc.best); o = b;
    for (int c = 0; c < 2; c++) { snprintf(b, sizeof b, "%s{\"width_px\":%.2f,\"width_mm\":%.3f,\"peak\":%.0f,\"clipped\":%.2f,\"rows\":%.0f}", c ? "," : "", lc.w[c], lc.dist > 0 ? lc.w[c] * lc.dist / f : 0, lc.pk[c], lc.clip[c], lc.rows[c]); o += b; }
    o += "],\"hist\":["; for (size_t i = 0; i < lc.hist.size(); i++) { snprintf(b, sizeof b, "%s%.2f", i ? "," : "", lc.hist[i]); o += b; } return o + "]}"; }
  string dir; bool rec_fail = false;

  static double pct(vector<double> v, double p) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); return v[std::min(v.size() - 1, size_t(p * v.size()))]; }
  void end() {
    state = FINISH; double wall = mono_ms() - t_start; if (nano.ok()) { nano.cmd("m0"); nano.cmd("i0"); nano.cmd(preview ? "l1" : "l0"); nano.cmd("r" + std::to_string(IDLE_HZ)); lasers_on = false; } rec_on = false; double te0 = mono_ms(); rec.stop(); double te1 = mono_ms(); tr->finish(); double te2 = mono_ms(); refresh(true); cov.drain(); printf("end: recorder %.0f ms, cleanup %.0f, display rebuild %.0f\n", te1 - te0, te2 - te1, mono_ms() - te2); size_t pts = 0; for (auto &r : tr->rec) if (r.second.L) pts += r.second.L->size();
    char b[1100]; snprintf(b, sizeof b, "frames %d in %.1f s, dot frames %d, tracked %d (%.1f%%), map dots %d, cloud %zu points\nimages %.2f ms typical (p95 %.2f), tracking %.2f (p95 %.2f), frame ready %.2f ms after arrival (p95 %.2f, worst %.1f); final cleanup %.0f ms\nskipped: %ld broken, %ld waiting too long, %ld without partner; recorded %ld images, %ld not written\nlasers: fast %.0f s, detail %.0f s; frames with both lines %ld\n",
      tr->nf, wall / 1e3, tr->n_dotf, tr->n_ok, 100. * tr->n_ok / std::max(1, tr->n_dotf), tr->n_conf(), pts, pct(t_img, .5), pct(t_img, .95), pct(t_trk, .5), pct(t_trk, .95), pct(t_lat, .5), pct(t_lat, .95), pct(t_lat, 1), tr->t_final, skipped, pairs.dropped.load(), pairs.lonely.load(), rec.n.load(), rec.lost.load(), t_mode[0] / 1e3, t_mode[1] / 1e3, tr->n_dual); fputs(b, stdout);
    double tsv = mono_ms(); if (!playing() || a.record) { bool ok = save(b, pts); printf("save %.0f ms\n", mono_ms() - tsv); std::lock_guard<std::mutex> l(sm); s.saved = ok ? dir : "could not save the cloud"; } fflush(stdout); state = DONE; wakelock(false);
    if (playing() && a.replay.empty() && play.complete && !src_name.empty()) save_frames(a.scans + "/" + src_name + "/cloud_frames.bin");      // a full replay brings an older scan's mesher data up to date
    if (playing() && a.replay.empty()) { play.stop(); { std::lock_guard<std::mutex> l(sm); s.saved = "replay of " + src_name + " finished (not saved)"; src_name.clear(); } src.clear(); } }      // a replay from the page: the rig may wake again
  bool save(const char *summary, size_t pts) {
    if (!rig::Recorder::mkdirs(dir)) return false; string p = dir + "/cloud_live.ply"; FILE *f = fopen(p.c_str(), "wb"); if (!f) return false; fprintf(f, "ply\nformat binary_little_endian 1.0\nelement vertex %zu\nproperty float x\nproperty float y\nproperty float z\nend_header\n", pts);
    for (auto &r : tr->rec) if (r.second.L) for (auto &x : *r.second.L) { V3 w = r.second.T * x; float q[3] = {(float)w.x, (float)w.y, (float)w.z}; fwrite(q, 4, 3, f); } bool ok = !ferror(f); ok &= !fclose(f); rig::Recorder::own(p); string t = dir + "/summary_live.txt"; if ((f = fopen(t.c_str(), "w"))) { fputs(summary, f); fclose(f); rig::Recorder::own(t); } save_frames(dir + "/cloud_frames.bin"); return ok; }
  // for the mesher: every laser frame with the scanner's pose (which side the camera saw each point from). SFR1, frame count,
  // then per frame R (row-major 3x3) and t as floats, point count, points in scanner coordinates
  bool save_frames(const string &p) {
    string tmp = p + ".tmp"; FILE *f = fopen(tmp.c_str(), "wb"); if (!f) return false; uint32_t n = 0; for (auto &r : tr->rec) n += r.second.L && !r.second.L->empty(); fwrite("SFR1", 1, 4, f); fwrite(&n, 4, 1, f);
    for (auto &r : tr->rec) { if (!r.second.L || r.second.L->empty()) continue; float h[12]; for (int i = 0; i < 9; i++) h[i] = (float)r.second.T.R.m[i]; h[9] = r.second.T.t.x; h[10] = r.second.T.t.y; h[11] = r.second.T.t.z; uint32_t k = r.second.L->size(); fwrite(h, 4, 12, f); fwrite(&k, 4, 1, f);
      for (auto &x : *r.second.L) { float q[3] = {(float)x.x, (float)x.y, (float)x.z}; fwrite(q, 4, 3, f); } }
    bool ok = !ferror(f); ok &= !fclose(f); if (ok) { std::error_code e; std::filesystem::rename(tmp, p, e); ok = !e; } if (ok) rig::Recorder::own(p); else std::remove(tmp.c_str()); return ok; }

  void refresh(bool force) {                                          // hand new laser frames to the display; everything again after a map correction
    if (force || tr->epoch != epoch) { epoch = tr->epoch; Coverage::Job j; j.rebuild = true; j.epoch = epoch + 1; for (auto &r : tr->rec) if (r.second.L) j.f.push_back({r.second.T, r.second.L}); cov.put(std::move(j)); }
    else if (!tr->placed.empty()) { Coverage::Job j; for (int f : tr->placed) { auto it = tr->rec.find(f); if (it != tr->rec.end() && it->second.L) j.f.push_back({it->second.T, it->second.L}); } cov.put(std::move(j)); } tr->placed.clear(); }

  void frame(rig::Shot *f) {
    double t0 = mono_ms();
#ifdef HAVE_CALIB
    if (state != SCAN && calibrating) { if (both(0, f)) { cb.frame(im[0].g.data(), im[1].g.data()); auto_exposure(); } return; }      // calibrating: every pair to the board detector
#endif
    if (state != SCAN && lchk) { laser_check_frame(f); return; }
    if (state != SCAN) { static double last = 0; if (t0 - last < 100) return; last = t0; if (both(0, f)) { std::lock_guard<std::mutex> l(sm); for (int c = 0; c < 2; c++) s.dots[c] = im[c].dots.size(); } return; }      // idle: just the dot count, 10x a second
    if (!both(0, f)) { skipped++; return; } if (im[0].dots.size() + im[1].dots.size() < 3) both(1, nullptr); double t1 = mono_ms(); trk::Frame fr; fr.mean = im[0].mean; for (int c = 0; c < 2; c++) { fr.dots[c] = im[c].dots; fr.peaks[c] = im[c].peaks; }
    trk::Info in = tr->process(fr); int dist = -1; if (in.ok && !tr->placed.empty()) { auto &r = tr->rec[tr->placed.back()]; if (r.L && !r.L->empty()) { vector<double> z; for (auto &x : *r.L) z.push_back(trk::norm(x)); std::nth_element(z.begin(), z.begin() + z.size() / 2, z.end()); dist = z[z.size() / 2]; } } note_lines(in.dots, in.ok); refresh(false); double t2 = mono_ms(); t_img.push_back(t1 - t0); t_trk.push_back(t2 - t1); if (!playing() || src_pace == 50) t_lat.push_back(t2 - std::max(f[0].ts, f[1].ts)); nrate++;
    std::lock_guard<std::mutex> l(sm); if (t2 - trate > 1000) { s.fps = nrate * 1e3 / (t2 - trate); trate = t2; nrate = 0; } s.frame = tr->nf; s.n_ok = tr->n_ok; s.n_dotf = tr->n_dotf; if (!in.dots) return; for (int c = 0; c < 2; c++) s.dots[c] = im[c].dots.size(); s.ok = in.ok; s.matches = in.match; s.lost_for = in.ok ? 0 : s.lost_for + 1; if (!in.ok) return; if (dist > 0) s.dist = s.dist < 0 ? dist : (int)std::lrint(s.dist + .15 * (dist - s.dist));      // smoothed: the two lasers alternate and hit at different depths
    s.T = tr->T; V3 lk = tr->T * V3{0, 0, 400}; if (look_f >= 0 && tr->nf - look_f < a.rate) { double df = tr->nf - look_f, v = trk::norm(lk - look) * a.rate / df; s.speed += std::min(1., df / (.2 * a.rate)) * (v - s.speed); } look = lk; look_f = tr->nf;
    if (tr->n_ok == 1) { V3 m; int n = 0; for (size_t i = 0; i < tr->pos.size(); i++) if (tr->alive[i]) { m = m + tr->pos[i]; n++; } if (n) s.c = disp(m * (1. / n)); }
    if (tr->n_ok % 10 == 0) { s.dotbuf.clear(); for (size_t i = 0; i < tr->pos.size(); i++) if (tr->conf(i)) { V3 p = disp(tr->pos[i]); float q[3] = {(float)p.x, (float)p.y, (float)p.z}; s.dotbuf.append((char *)q, 12); } } }

  void health() {                                                     // twice a second: what the person holding it needs to know
#ifdef __linux__
    if (!rig::usb_socket().empty() && getppid() == 1) { puts("the app is gone: quitting"); g_quit = true; }      // no root: we're the app's child; don't outlive it
#endif
    if (a.replay.empty()) { bool want = !playing() && (mono_ms() - seen < IDLE_MS || state == SCAN || state == FINISH);       // the scan page asks for /status a few times a second
      if (asleep && want) { asleep = false; puts("scan page open: waking cameras + Nano"); connect(); } else if (!asleep && !want) { puts("nobody watching: cameras + Nano asleep"); rest(); } }
    vector<std::pair<string, bool>> m; bool live = !playing() && !asleep, both_ok = cam[0] && cam[1] && cam[0]->alive() && cam[1]->alive(); double now = mono_ms();
    for (int i = 0; i < 2; i++) camfps[i] = cam[i] ? cam[i]->fps.load() : 0; if (playing()) m.push_back({"Replaying " + (src_name.empty() ? string("a recording") : src_name) + " (no cameras needed)", false}); else if (a.replay.empty() && asleep) m.push_back({"Waking up the cameras and Nano...", false});
    if (live) { int n = 0; for (int i = 0; i < 2; i++) if (cam[i]) { n++; if (!cam[i]->error.empty()) m.push_back({"Camera on USB " + cam[i]->info.port + ": " + cam[i]->error, true}); else if (now - cam[i]->last > 1500 && now - still_since > 3000) m.push_back({"Camera on USB " + cam[i]->info.port + (trig ? ": no pictures. Is its trigger wire on the Nano?" : ": no pictures"), true}); }
      if (n < 2) m.push_back({n ? "Only 1 camera found. Scanning needs both." : "No USB cameras found.", true}); if (!trig) m.push_back({"No Nano (" + nano.error + "): cameras not synced, no laser control.", true}); if (!cam_err.empty()) m.push_back({cam_err, true});
      bool gone = false; for (auto &c : cam) gone |= c && !c->alive(); if (state != SCAN && (gone || n < 2) && ++cam_retry >= 6) { cam_retry = 0; auto v = rig::find_cams(); if (gone || (int)v.size() > n) connect(); } }
    if (!calibrated && !playing()) m.push_back({"Not calibrated yet: open Calibrate (start screen or Past scans) to set up this rig", true});
    if (state == SCAN) { if (rec_fail) m.push_back({"NOT RECORDING: can't write to " + a.scans, true}); else if (rec_on) { char b[96]; snprintf(b, sizeof b, "Recording: %ld images, %.0f GB free", rec.n.load(), rig::Recorder::free_gb(a.scans)); m.push_back({b, false}); } if (rec.full) m.push_back({"Storage almost full: recording stopped", true}); if (rec.lost && !rec.full) m.push_back({std::to_string(rec.lost.load()) + " images could not be written", true}); if (pairs.dropped > 0) m.push_back({std::to_string(pairs.dropped.load()) + " frames skipped live (still recorded)", false}); }
    double t = atof(rig::word("/sys/class/power_supply/battery/temp").c_str()) / 10; int b = -1; string cap = rig::word("/sys/class/power_supply/battery/capacity"); if (!cap.empty()) b = atoi(cap.c_str()); if (t > 43) m.push_back({"Phone is getting hot (" + std::to_string((int)t) + " C)", true}); if (b >= 0 && b < 15) m.push_back({"Battery " + std::to_string(b) + "%", true});
    std::lock_guard<std::mutex> l(sm); if (state == DONE && !s.saved.empty()) m.push_back({"Saved: " + s.saved, false}); s.temp = t; s.batt = b; s.ready = both_ok && calibrated; s.msg = std::move(m); }

  void command() { std::pair<string, string> c; { std::lock_guard<std::mutex> l(cm); if (cmds.empty()) return; c = cmds.front(); cmds.pop_front(); } bool live = !playing(); auto &w = c.first;
    if (w == "quit") { g_quit = true; return; }      // the app closing us (no root: it can't just kill us and lose a running scan)
    if (w == "stop" && state == SCAN) end(); else if (w == "delete") del(c.second); else if (w == "replay") { size_t k = c.second.find(':'); replay(c.second.substr(0, k), k != string::npos && c.second.substr(k + 1) == "fast" ? 0 : 50); } else if (w == "export") exp_start(c.second); else if (!live) return; else if (w == "start" && state != SCAN && cam[0] && cam[1] && cam[0]->alive() && cam[1]->alive()) {
#ifdef HAVE_CALIB
      if (calibrating) cal_stop();
#endif
      begin(); } else if (state == SCAN) return;
    else if (w == "rescan") connect(); else if (w == "swap") { swap = !swap; pairs.clear(); rig::Recorder::mkdirs(a.scans); if (FILE *f = fopen((a.scans + "/swap").c_str(), "w")) { fputs(swap ? "1" : "0", f); fclose(f); } } else if (w == "exp") { a.exp = std::clamp(c.second == "-1" ? a.exp - std::max(1, a.exp / 5) : a.exp + std::max(1, a.exp / 5), 1, trig ? 9 : 330); for (auto &k : cam) if (k) k->exposure(a.exp); expo = a.exp; }      // triggered at 50 Hz: the laser is only on for the first ~0.9 ms
#ifdef HAVE_CALIB
    else if (w == "cal_start") cal_start(atof(c.second.c_str())); else if (w == "cal_stop") cal_stop(); else if (w == "cal_solve") cal_solve();
#endif
    else if (w == "cal_reload") cal_reload();
    else if (w == "preview") { preview = c.second == "1"; if (nano.ok()) nano.cmd(preview ? "l1" : "l0"); }      // Cameras view open: light the dots
    else if (w == "laser_check" && state != SCAN && !calibrating) laser_check(c.second == "A" ? 'A' : c.second == "B" ? 'B' : 0);
    else if (w == "laser_mode" && (c.second == "auto" || c.second == "fast" || c.second == "detail")) { lmode = c.second; mode_since = -1; printf("laser mode: %s\n", lmode.c_str()); }
    else if (w == "lasers" && nano.ok()) { lasers_on = !lasers_on; nano.cmd(lasers_on ? "m1" : "m0"); } }

  // ---- calibration in the app: board on any screen or paper, both cameras; the result replaces calib.txt (old one kept as .bak)
  bool calibrating = false; int cal_exp = 30, ae_n = 0; std::thread cal_th; std::atomic<bool> cal_busy{false};
#ifdef HAVE_CALIB
  calib::Calibrator cb;
  void cal_start(double square_mm) {
    if (calibrating || state == SCAN || square_mm < 3 || square_mm > 200 || cal_busy || !cam[0] || !cam[1]) return; cb.begin(square_mm); calibrating = true; cal_exp = 30;
    if (nano.ok()) { nano.cmd("m0"); nano.cmd("l0"); nano.cmd("r" + std::to_string(IDLE_HZ)); } for (auto &c : cam) if (c) c->exposure(cal_exp); printf("calibration started, square %.2f mm\n", square_mm); }
  void cal_stop() { calibrating = false; cb.stop(); for (auto &c : cam) if (c) c->exposure(a.exp); if (nano.ok()) nano.cmd(preview ? "l1" : "l0"); }
  void auto_exposure() {                                              // the board is lit by the room / its screen, not the rings: bright 99th percentile ~190
    if (++ae_n % 5) return; vector<uint8_t> v; v.reserve(16000); for (size_t i = 0; i < im[0].g.size(); i += 61) v.push_back(im[0].g[i]); std::nth_element(v.begin(), v.begin() + v.size() * 99 / 100, v.end()); int p = std::max<int>(v[v.size() * 99 / 100], 1);
    int e = std::clamp((int)std::lround(cal_exp * 190.0 / p), 3, 400); if (std::abs(e - cal_exp) * 10 < cal_exp) return; cal_exp = (cal_exp + e) / 2; for (auto &c : cam) if (c) c->exposure(cal_exp); }
  void cal_solve() {
    if (cal_busy) return; if (cal_th.joinable()) cal_th.join(); cal_busy = true; calibrating = false; cb.stop(); for (auto &c : cam) if (c) c->exposure(a.exp);
    cal_th = std::thread([this] { trk::pin(trk::cores().fast); double v[101]; bool ok = cb.solve(v);
      if (ok) { string tmp = a.calib + ".new"; FILE *f = fopen(tmp.c_str(), "w"); bool w = f; if (f) { for (double x : v) w &= fprintf(f, "%.17g\n", x) > 0; w &= !fclose(f); }
        if (w) { std::error_code e; std::filesystem::copy_file(a.calib, a.calib + ".bak", std::filesystem::copy_options::overwrite_existing, e); std::filesystem::rename(tmp, a.calib, e); w = !e; }
        if (w) { std::lock_guard<std::mutex> l(cm); cmds.push_back({"cal_reload", ""}); } printf("calibration %s: %s\n", w ? "saved" : "NOT saved", a.calib.c_str()); }
      cal_busy = false; }); }
#endif
  void cal_reload() { trk::Calib c2; if (!c2.load(a.calib.c_str())) return; cal = c2; for (int c = 0; c < 2; c++) im[c].calibrate(cal, c); calibrated = true; puts("new calibration loaded"); }

  // ---- past scans: list, cloud (thinned to at most `max` points), delete
  static bool scan_name(const string &n) { if (n.size() < 6 || n.size() > 64 || n.compare(0, 5, "scan_")) return false; for (char c : n) if (!isalnum((unsigned char)c) && c != '_') return false; return true; }
  static bool ply(const string &p, string &data, long &n) {            // our own binary float xyz PLY
    data = rig::slurp(p); size_t e = data.find("end_header\n"), v = data.find("element vertex "); if (e == string::npos || v == string::npos || v > e) return false; n = atol(data.c_str() + v + 15); e += 11; if ((long)(data.size() - e) < n * 12) n = (data.size() - e) / 12; data.erase(0, e); return true; }
  // scan sizes (the camera images are most of it: 0.5-1 GB a scan); remembered per scan, counted again when it changes
  std::map<string, std::pair<int64_t, int64_t>> sizes; std::mutex szm;                          // name -> (stamp, bytes)
  int64_t scan_bytes(const string &n, bool busy) {
    string d = a.scans + "/" + n; std::error_code e; int64_t stamp = 0; for (const char *f : {"cloud_frames.bin", "summary_live.txt", "raw/frames.csv"}) { auto t = std::filesystem::last_write_time(d + "/" + f, e); if (!e) stamp ^= (int64_t)t.time_since_epoch().count(); e.clear(); }
    { std::lock_guard<std::mutex> l(szm); auto it = sizes.find(n); if (!busy && it != sizes.end() && it->second.first == stamp) return it->second.second; }
    int64_t b = 0; for (auto it = std::filesystem::recursive_directory_iterator(d, std::filesystem::directory_options::skip_permission_denied, e); !e && it != std::filesystem::recursive_directory_iterator(); it.increment(e)) { if (it->is_regular_file(e)) { auto z = it->file_size(e); if (!e) b += z; } e.clear(); }
    if (!busy) { std::lock_guard<std::mutex> l(szm); sizes[n] = {stamp, b}; } return b; }
  string storage_json() {
    std::error_code e; auto sp = std::filesystem::space(a.scans, e); int64_t tot = 0; for (auto &n : rig::ls(a.scans)) if (scan_name(n)) tot += scan_bytes(n, state != DONE && state != IDLE && a.scans + "/" + n == dir);
    return "{\"free\":" + std::to_string(e ? -1 : (int64_t)sp.available) + ",\"total\":" + std::to_string(e ? -1 : (int64_t)sp.capacity) + ",\"scans\":" + std::to_string(tot) + "}"; }
  string scans_json() {
    auto v = rig::ls(a.scans); std::sort(v.rbegin(), v.rend()); string o = "["; bool first = true;
    for (auto &n : v) { if (!scan_name(n)) continue; string d = a.scans + "/" + n, p = d + "/cloud_live.ply", h = rig::slurp_head(p, 256), sum = rig::slurp(d + "/summary_live.txt"); size_t k = h.find("element vertex "); long pts = k == string::npos ? -1 : atol(h.c_str() + k + 15);
      sum = sum.substr(0, sum.find('\n')); bool busy = state != DONE && state != IDLE && d == dir; o += (first ? "{" : ",{") + string("\"name\":\"") + n + "\",\"bytes\":" + std::to_string(scan_bytes(n, busy)) + ",\"points\":" + std::to_string(pts) + ",\"summary\":\"" + esc(sum) + "\",\"busy\":" + (busy ? "true" : "false") + ",\"raw\":" + (rig::slurp_head(d + "/raw/frames.csv", 4).empty() ? "false" : "true") + "}"; first = false; }
    return o + "]"; }
  Res cloud(const string &n, size_t mx) {
    string d; long k; if (!scan_name(n) || !ply(a.scans + "/" + n + "/cloud_live.ply", d, k)) return {404, "text/plain", "no cloud"}; size_t st = std::max<size_t>(1, (k + mx - 1) / std::max<size_t>(mx, 1)); uint32_t m = (k + st - 1) / st;
    string o((char *)&m, 4); o.reserve(4 + 12 * (size_t)m); for (long i = 0; i < k; i += st) o.append(d, 12 * i, 12); return {200, "application/octet-stream", o}; }
  static void rm_rf(const string &p) { std::error_code e; std::filesystem::remove_all(p, e); }
  // export: any of cloud / images / mesh (beta) of a saved scan, into the exports folder (the phone's Download folder)
  struct { std::mutex m; string state = "idle", file, error, name; double pct = 0; } ex; std::thread ex_th;
  void exp_start(const string &arg) {                                 // "scan_<time>:cloud,images,mesh"
    { std::lock_guard<std::mutex> l(ex.m); if (ex.state == "busy") return; } size_t k = arg.find(':'); string name = arg.substr(0, k), parts = k == string::npos ? "cloud" : arg.substr(k + 1); if (!scan_name(name)) return;
    if (ex_th.joinable()) ex_th.join(); { std::lock_guard<std::mutex> l(ex.m); ex.state = "busy"; ex.pct = 0; ex.file.clear(); ex.error.clear(); ex.name = name; }
    ex_th = std::thread([this, name, parts] { trk::pin(trk::cores().all); string err, out = export_scan(name, parts, err); std::lock_guard<std::mutex> l(ex.m); ex.state = err.empty() ? "done" : "failed"; ex.file = out; ex.error = err; ex.pct = 1; }); }
  string export_scan(const string &name, const string &parts, string &err) {
    bool c = parts.find("cloud") != string::npos, im = parts.find("images") != string::npos, me = parts.find("mesh") != string::npos; string d = a.scans + "/" + name;
    auto prog = [&](double p) { std::lock_guard<std::mutex> l(ex.m); ex.pct = p; };
    if (!rig::Recorder::mkdirs(a.exports)) { err = "can't write to " + a.exports; return ""; }
    string cloud = (c || me) ? rig::slurp(d + "/cloud_live.ply") : "", meshply;
    bool good_mesh = false;
    if (me) { auto fr = xport::read_frames(d + "/cloud_frames.bin"); xport::Mesh m;
      if (!fr.empty()) { size_t np = 0; for (auto &x : fr) np += x.p.size() / 3; m = xport::tsdf(fr, np > 2500000 ? 1.0 : .75, [&](double p) { prog(.05 + .3 * p); }); good_mesh = true; }      // made with the scanner poses: the good one
      else { string pts; long np; if (!ply(d + "/cloud_live.ply", pts, np) || np < 100) { err = "this scan has no point cloud to mesh"; return ""; }       // older scan (until replayed once): the rough mesh from the points alone
        m = xport::mesh((const float *)pts.data(), np, np > 3000000 ? 1.5 : 1.0, [&](double p) { prog(.05 + .3 * p); }); }
      if (m.f.empty()) { err = "mesh came out empty"; return ""; } meshply = xport::mesh_ply(m); printf("export %s: %s mesh %zu triangles\n", name.c_str(), good_mesh ? "surface" : "rough", m.f.size() / 3); }
    const string mesh_name = good_mesh ? "_mesh.ply" : "_mesh_rough.ply";
    if (c && cloud.empty()) { err = "this scan has no point cloud"; return ""; }
    string out;
    if (!im && c + me == 1) { out = a.exports + "/" + name + (c ? string("_cloud.ply") : mesh_name); const string &b = c ? cloud : meshply; FILE *f = fopen(out.c_str(), "wb"); bool ok = f && fwrite(b.data(), 1, b.size(), f) == b.size(); if (f) ok &= !fclose(f); if (!ok) { err = "write failed (storage full?)"; return ""; } }
    else { out = a.exports + "/" + name + ".zip"; xport::Zip z; if (!z.open(out)) { err = z.error; return ""; }
      if (c) z.add(name + "/cloud.ply", cloud); if (me) z.add(name + "/" + mesh_name.substr(1), meshply); string sum = rig::slurp(d + "/summary_live.txt"); if (!sum.empty()) z.add(name + "/summary.txt", sum);
      if (im) { string r = d + "/raw"; for (const char *f : {"frames.csv", "meta.json"}) z.add(name + "/raw/" + f, rig::slurp(r + "/" + f)); auto A = rig::ls(r + "/A"), B = rig::ls(r + "/B"); size_t tot = A.size() + B.size(), k = 0;
        for (auto *L : {&A, &B}) for (auto &f : *L) { string sub = L == &A ? "A/" : "B/"; if (!z.add(name + "/raw/" + sub + f, rig::slurp(r + "/" + sub + f))) break; if (++k % 200 == 0) prog(.35 + .65 * k / std::max<size_t>(tot, 1)); } }
      if (!z.close() || !z.error.empty()) { err = z.error; std::error_code e; std::filesystem::remove(out, e); return ""; } }
    rig::Recorder::own(out); printf("exported %s -> %s\n", name.c_str(), out.c_str()); return out; }

  void del(const string &n) { if (!scan_name(n) || ((state == SCAN || state == FINISH) && a.scans + "/" + n == dir)) return; rm_rf(a.scans + "/" + n); printf("deleted %s\n", n.c_str()); }

  Res file(const string &n, const char *type) { string b = rig::slurp(a.www + "/" + n); return b.empty() ? Res{404, "text/plain", "missing " + n} : Res{200, type, b}; }
  Res answer(const Req &r) {
    auto num = [&](const char *k) { auto i = r.q.find(k); return i == r.q.end() ? 0ul : strtoul(i->second.c_str(), nullptr, 10); };
    if (r.path == "/cmd") { if (r.method != "POST" || !r.own) return {403, "text/plain", "no"}; auto w = r.q.find("do"), v = r.q.find("v"); if (w == r.q.end()) return {400, "text/plain", "do what?"}; std::lock_guard<std::mutex> l(cm); if (cmds.size() < 10) cmds.push_back({w->second, v == r.q.end() ? "" : v->second}); return {200, "application/json", "{}"}; }
    if (r.path == "/calib") { seen = mono_ms();
#ifdef HAVE_CALIB
      string j = cb.json(); j.insert(1, string("\"available\":true,\"busy\":") + (cal_busy ? "true" : "false") + ",\"calibrated\":" + (calibrated ? "true" : "false") + ",\"exposure\":" + std::to_string(cal_exp) + ","); return {200, "application/json", j};
#else
      return {200, "application/json", string("{\"available\":false,\"calibrated\":") + (calibrated ? "true" : "false") + "}"};
#endif
    }
    if (r.path == "/ping") { static const char *N[] = {"ready", "scanning", "finishing", "done"}; return {200, "text/plain", N[state]}; }      // for the app: is it up, is a scan running (without waking the rig)
    if (r.path == "/storage") return {200, "application/json", storage_json()};
    if (r.path == "/scans") return {200, "application/json", scans_json()}; if (r.path == "/cloud") { auto i = r.q.find("name"); return cloud(i == r.q.end() ? "" : i->second, num("max") ? num("max") : 2000000); }
    if (r.path == "/lasercheck") { seen = mono_ms(); return {200, "application/json", laser_check_json()}; }
    if (r.path == "/status") { if (!r.q.count("quiet")) seen = mono_ms(); return {200, "application/json", status()}; } if (r.path == "/voxels") return {200, "application/octet-stream", cov.voxels(num("since"))}; if (r.path == "/levels") return {200, "application/octet-stream", cov.levels(num("since"))};
    if (r.path == "/shapes") return {200, "application/json", "{\"ver\":0,\"cyl\":[],\"planes\":0,\"tiles\":0,\"secs\":0}"}; if (r.path == "/shapes_all") return {200, "application/json", "[]"}; if (r.path == "/dots") { std::lock_guard<std::mutex> l(sm); return {200, "application/octet-stream", s.dotbuf}; }
    if (r.path == "/preview") { rig::Jpeg j; { std::lock_guard<std::mutex> l(pm); j = shown[num("cam") & 1]; } if (!j) return {404, "text/plain", "no picture yet"}; return {200, "image/jpeg", string(j->begin(), j->end())}; }
    if (r.path == "/" || r.path == "/index.html") { Res o = file("viewer.html", "text/html; charset=utf-8"); size_t k = o.body.rfind("</body>"); if (o.code == 200 && k != string::npos) o.body.insert(k, "<script type=\"module\" src=\"./controls.js\"></script>\n"); return o; }
    if (r.path == "/library.html" || r.path == "/library") return file("library.html", "text/html; charset=utf-8");
    if (r.path == "/calibrate.html" || r.path == "/calibrate") return file("calibrate.html", "text/html; charset=utf-8");
    if (r.path == "/lasercheck.html") return file("lasercheck.html", "text/html; charset=utf-8");
    if (r.path == "/board.png") return file("board.png", "image/png");
    for (const char *n : {"controls.js", "three.module.min.js", "OrbitControls.js"}) if (r.path == string("/") + n) return file(n, "text/javascript"); return {404, "text/plain", "not found"}; }

  string status() {
    size_t vox = cov.size(), good = cov.good(); int ep = cov.epoch(); std::lock_guard<std::mutex> l(sm); static const char *N[] = {"ready", "scanning", "finishing", "done"}; char b[1600]; const trk::M3 &R = s.T.R; V3 t = disp(s.T.t);
    int n = snprintf(b, sizeof b, "{\"state\":\"%s\",\"ready\":%s,\"frame\":%d,\"frames\":%ld,\"tracking\":%s,\"lost_for\":%d,\"matches\":%d,\"fps_in\":%d,\"fps_done\":%.1f,\"dropped\":%ld,\"voxels\":%zu,\"voxel_mm\":%g,\"ok_frac\":%.3f,\"dist_mm\":%s,\"dist_target\":400,\"speed_mm_s\":%.0f,\"speed_ok\":%d,\"laser_mode\":\"%s\",\"laser_auto\":%s,\"laser_choice\":\"%s\",\"pattern\":%d,\"done_pct\":%.1f,\"epoch\":%d,\"battery\":%d,\"temp_c\":%.1f,"
      "\"bounds\":[[%.0f,%.0f,%.0f],[%.0f,%.0f,%.0f]],\"pose\":[[%.6f,%.6f,%.6f,%.3f],[%.6f,%.6f,%.6f,%.3f],[%.6f,%.6f,%.6f,%.3f],[0,0,0,1]],", N[state], s.ready ? "true" : "false", s.frame, !playing() ? (long)s.frame : std::max<long>(s.frame, play.total), s.ok ? "true" : "false", s.lost_for, s.matches, a.rate, s.fps, pairs.dropped.load(), vox, cov.v, (double)s.n_ok / std::max(1, s.n_dotf),
      s.dist > 0 ? std::to_string(s.dist).c_str() : "null", s.speed, speed_ok.load(), cur_m == 2 ? "detail" : "fast", lmode == "auto" ? "true" : "false", lmode.c_str(), cur_i < 0 ? 1 : cur_i, 100. * good / std::max<size_t>(1, vox), ep, s.batt, s.temp, s.c.x - 200, s.c.y - 200, s.c.z - 200, s.c.x + 200, s.c.y + 200, s.c.z + 200, R[0][0], R[0][1], R[0][2], t.x, R[2][0], R[2][1], R[2][2], t.y, -R[1][0], -R[1][1], -R[1][2], t.z);
    string o(b, std::min<size_t>(n, sizeof b - 1)); { std::lock_guard<std::mutex> l(ex.m); o += "\"replay\":\"" + esc(src_name) + "\",\"export\":{\"state\":\"" + ex.state + "\",\"name\":\"" + esc(ex.name) + "\",\"pct\":" + std::to_string((int)(100 * ex.pct)) + ",\"file\":\"" + esc(ex.file) + "\",\"error\":\"" + esc(ex.error) + "\"},"; } o += "\"cams\":["; for (int c = 0; c < 2; c++) { int p = swap ? 1 - c : c; snprintf(b, sizeof b, "%s{\"fps\":%.0f,\"dots\":%d,\"exp\":%d}", c ? "," : "", camfps[p].load(), s.dots[c], expo.load()); o += b; } o += "],\"messages\":["; bool first = true; for (auto &m : s.msg) { o += string(first ? "" : ",") + "{\"text\":\"" + esc(m.first) + "\",\"bad\":" + (m.second ? "true}" : "false}"); first = false; } return o + "]}"; }
 public: std::atomic<double> camfps[2] = {0, 0}; };

// ---------------------------------------------------------------- --probe: is the hardware usable on this computer?
static int probe(const Args &a) {
  auto v = rig::find_cams(); printf("scanner cameras found: %zu\n", v.size()); for (auto &c : v) printf("  %s, USB port %s\n", c.name.c_str(), c.port.c_str());
  rig::Nano n; bool t = !a.free && n.open_(); printf("Nano: %s\n", t ? n.banner.substr(0, 60).c_str() : a.free ? "not used (--free)" : n.error.c_str());
  if (t) for (const char *c : {"s", "w0", "x1", "m0", "l1", "i0"}) n.cmd(c); if (t) n.cmd("r" + std::to_string(a.rate));
  vector<std::unique_ptr<rig::Cam>> cs; for (size_t i = 0; i < v.size() && i < 2; i++) { auto c = std::make_unique<rig::Cam>(); c->info = v[i]; c->sink = [](rig::Shot) {}; bool ok = c->start(t ? 120 : 30, a.exp, t); printf("camera %c: %s%s%s\n", "AB"[i], ok ? "started" : c->error.c_str(), c->notes.empty() ? "" : " | ", c->notes.c_str()); cs.push_back(std::move(c)); }
  if (t) n.cmd("g"); puts("measuring for 3 s (LED rings flash, lasers stay off)..."); rig::sleep_ms(3200);
  bool good = cs.size() == 2 && t; for (size_t i = 0; i < cs.size(); i++) { auto &c = *cs[i]; double f = c.fps; printf("camera %c: %.1f fps, %ld frames, %ld broken%s%s\n", "AB"[i], f, c.frames.load(), c.bad.load(), c.error.empty() ? "" : " | ", c.error.c_str()); good &= c.alive() && std::fabs(f - a.rate) < 3; }
  if (t) { printf("Nano says: %s\n", n.cmd("?").c_str()); n.cmd("s"); } for (auto &c : cs) c->stop();
  puts(good ? "VERDICT: OK, both cameras triggered by the Nano at the scan rate. Ready to scan." : cs.size() < 2 ? "VERDICT: need both cameras." : !t ? "VERDICT: no Nano: cameras can't be synced or the lights switched." : "VERDICT: cameras aren't following the Nano's trigger (see the fps above and any notes).");
  return good ? 0 : 1; }

int main(int ac, char **av) {
  Args a;
#ifdef _WIN32
  setvbuf(stdout, nullptr, _IONBF, 0);                  // Windows' C runtime has no line buffering
#else
  setvbuf(stdout, nullptr, _IOLBF, 0);
#endif
  bool probe_only = false;
  for (int i = 1; i < ac; i++) { string k = av[i]; auto v = [&]() -> string { if (++i >= ac) { fprintf(stderr, "%s needs a value\n", k.c_str()); exit(2); } return av[i]; }; if (k == "--calib") a.calib = v(); else if (k == "--www") a.www = v(); else if (k == "--scans") a.scans = v(); else if (k == "--port") a.port = stoi(v()); else if (k == "--rate") a.rate = stoi(v()); else if (k == "--exp") a.exp = stoi(v()); else if (k == "--swap") a.swap = true; else if (k == "--free") a.free = true; else if (k == "--replay") a.replay = v(); else if (k == "--pace") a.pace = stod(v()); else if (k == "-n") a.n = stol(v()); else if (k == "--record") a.record = true; else if (k == "--exit") a.exit = true; else if (k == "--lan") a.lan = true; else if (k == "--exports") a.exports = v(); else if (k == "--usb-socket") rig::usb_socket() = v(); else if (k == "--probe") probe_only = true; else { fprintf(stderr, "unknown option %s\n", k.c_str()); return 2; } }
  if (probe_only) return probe(a);
  if (a.exports.empty()) a.exports = a.scans + "/exports";
  if (a.calib.empty() || a.www.empty()) { fprintf(stderr, "needs --calib and --www (see the top of scanner.cpp)\n"); return 2; }
#ifdef _WIN32
  signal(SIGINT, [](int) { g_quit = true; }); signal(SIGTERM, [](int) { g_quit = true; });      // Ctrl+C: a running scan is saved first
#else
  signal(SIGPIPE, SIG_IGN); struct sigaction sa{}; sa.sa_handler = [](int) { g_quit = true; }; sigaction(SIGINT, &sa, nullptr); sigaction(SIGTERM, &sa, nullptr); sigaction(SIGHUP, &sa, nullptr);
#endif
#ifdef __linux__
#if defined(__aarch64__)
  { struct sigaction sy{}; sy.sa_flags = SA_SIGINFO; sy.sa_sigaction = [](int, siginfo_t *si, void *uc) {             // Android apps run under a seccomp filter: a blocked system call
      static unsigned char seen[512]; int nr = si->si_syscall; if (nr >= 0 && nr < 512 && !seen[nr]) { seen[nr] = 1; char b[64]; int n = snprintf(b, sizeof b, "blocked system call %d (made it fail instead)\n", nr); [[maybe_unused]] ssize_t w = write(1, b, n); }   // would kill us; log it and return -ENOSYS
      ((ucontext_t *)uc)->uc_mcontext.regs[0] = (unsigned long)-ENOSYS; };
    sigaction(SIGSYS, &sy, nullptr); }
#endif
  prctl(PR_SET_TIMERSLACK, 1000UL);                     // Android wakes background sleepers ~50 ms late otherwise
#endif
  int r = (new Scanner(a))->run();                  // never freed: web requests may still be using it while the process ends
  fflush(stdout); _exit(r); }
