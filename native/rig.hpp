// Hardware side of the live scanner: USB cameras (V4L2), the Nano sync box, recordings played back as cameras, recorder.
#pragma once
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstring>
#include <ctime>
#include <deque>
#include <dirent.h>
#include <fcntl.h>
#include <functional>
#include <linux/usbdevice_fs.h>
#include <linux/videodev2.h>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace rig {
using std::string; using std::vector;
inline double mono_ms() { timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec * 1e-6; }
inline void sleep_ms(double ms) { if (ms <= 0) return; timespec t{(time_t)(ms / 1000), (long)(std::fmod(ms, 1000) * 1e6)}; nanosleep(&t, nullptr); }
inline string slurp(const string &p) { string s; int f = open(p.c_str(), O_RDONLY | O_CLOEXEC); if (f < 0) return s; char b[4096]; ssize_t n; while ((n = read(f, b, sizeof b)) > 0) s.append(b, n); close(f); return s; }
inline string slurp_head(const string &p, size_t n) { string s(n, 0); int f = open(p.c_str(), O_RDONLY | O_CLOEXEC); if (f < 0) return ""; ssize_t k = read(f, s.data(), n); close(f); s.resize(k > 0 ? k : 0); return s; }
inline string word(const string &p) { string s = slurp(p); while (!s.empty() && isspace((unsigned char)s.back())) s.pop_back(); return s; }
inline vector<string> ls(const string &d) { vector<string> v; DIR *h = opendir(d.c_str()); if (!h) return v; while (dirent *e = readdir(h)) if (e->d_name[0] != '.') v.push_back(e->d_name); closedir(h); std::sort(v.begin(), v.end()); return v; }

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
  bool finished() { std::lock_guard<std::mutex> l(m); return closed && (q[0].empty() || q[1].empty()); }
 private:
  std::mutex m; std::condition_variable cv; std::deque<Shot> q[2]; bool closed = false; };

struct CamInfo { string node, port, name; };                      // node "video2", port "2-1.4" (physical USB socket: both cameras have the same serial)
inline vector<CamInfo> find_cams() {
  vector<CamInfo> v; for (auto &n : ls("/sys/class/video4linux")) { if (n.compare(0, 5, "video")) continue; string d = "/sys/class/video4linux/" + n + "/device"; char p[4096]; if (!realpath((d + "/driver").c_str(), p) || !strstr(p, "uvcvideo") || !realpath(d.c_str(), p)) continue; string s = p, id = s.substr(s.rfind('/') + 1);
    int f = open(("/dev/" + n).c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC); if (f < 0) continue; v4l2_format q{}; q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; bool ok = !ioctl(f, VIDIOC_G_FMT, &q); close(f); if (ok) v.push_back({n, id.substr(0, id.find(':')), word("/sys/class/video4linux/" + n + "/name")}); }
  std::sort(v.begin(), v.end(), [](const CamInfo &a, const CamInfo &b) { return a.port < b.port; }); return v; }

class Cam {
 public:
  CamInfo info; string error; std::atomic<long> frames{0}, bad{0}; std::atomic<double> last{0}, fps{0}; std::function<void(Shot)> sink;
  ~Cam() { stop(); }
  bool start(int fps_, int exp_, bool trig) {                      // exp in 0.1 ms
    exp = exp_; fd = open(("/dev/" + info.node).c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC); if (fd < 0) return fail("can't open");
    v4l2_format f{}; f.type = CAP; f.fmt.pix.width = 1280; f.fmt.pix.height = 800; f.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG; if (io(VIDIOC_S_FMT, &f)) return fail("can't set 1280x800 MJPEG"); if (f.fmt.pix.width != 1280 || f.fmt.pix.height != 800) { errno = EINVAL; return fail("no 1280x800 mode"); }
    v4l2_streamparm sp{}; sp.type = CAP; sp.parm.capture.timeperframe = {1, (unsigned)fps_}; io(VIDIOC_S_PARM, &sp);
    set(V4L2_CID_FOCUS_AUTO, 0); v4l2_requestbuffers r{}; r.count = 8; r.type = CAP; r.memory = V4L2_MEMORY_MMAP; if (io(VIDIOC_REQBUFS, &r)) return fail("no buffers");
    for (unsigned i = 0; i < r.count; i++) { v4l2_buffer b{}; b.index = i; b.type = CAP; b.memory = V4L2_MEMORY_MMAP; if (io(VIDIOC_QUERYBUF, &b)) return fail("no buffers"); void *p = mmap(nullptr, b.length, PROT_READ, MAP_SHARED, fd, b.m.offset); if (p == MAP_FAILED) return fail("no buffers"); buf.push_back({p, b.length}); io(VIDIOC_QBUF, &b); }
    int t = CAP; if (io(VIDIOC_STREAMON, &t)) return fail(errno == ENOSPC ? "USB can't fit another camera (bandwidth)" : "stream won't start");
    on = true; th = std::thread([this] { trk::pin(trk::cores().all); loop(); }); sleep_ms(200); controls(); trigger(trig); return true; }      // opening a stream resets the exposure: set it after
  // The driver skips a write that matches the value it remembers, but the camera forgets its settings when the stream opens
  // or it is replugged (the driver still said 0.9 ms while the camera ran at a long exposure). Write a different value first.
  void force(unsigned id, int v, int other) { set(id, other); sleep_ms(20); set(id, v); }
  void controls() { force(V4L2_CID_EXPOSURE_AUTO, 1, 3); force(V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0, 1); force(V4L2_CID_EXPOSURE_ABSOLUTE, exp, exp + 1); force(V4L2_CID_GAIN, 0, 1); force(V4L2_CID_SHARPNESS, 0, 1); force(V4L2_CID_AUTO_WHITE_BALANCE, 0, 1); force(V4L2_CID_BACKLIGHT_COMPENSATION, 0, 1); force(V4L2_CID_POWER_LINE_FREQUENCY, 0, 1); }
  void exposure(int e) { exp = e; force(V4L2_CID_EXPOSURE_ABSOLUTE, e, e + 1); }
  int exposure_now() { return get(V4L2_CID_EXPOSURE_ABSOLUTE); }
  bool trigger(bool t) { for (int i = 0; i < 5; i++) { set(V4L2_CID_FOCUS_AUTO, !t); sleep_ms(50); set(V4L2_CID_FOCUS_AUTO, t); if (get(V4L2_CID_FOCUS_AUTO) == t) return true; sleep_ms(100); } error = "trigger mode didn't stick"; return false; }   // write the opposite first: the driver can report a stale value
  void stop() { on = false; if (th.joinable()) th.join(); if (fd >= 0) { int t = CAP; io(VIDIOC_STREAMOFF, &t); set(V4L2_CID_FOCUS_AUTO, 0); for (auto &b : buf) munmap(b.first, b.second); buf.clear(); close(fd); fd = -1; } }
  bool alive() const { return on && !lost; }
 private:
  static constexpr unsigned CAP = V4L2_BUF_TYPE_VIDEO_CAPTURE; int fd = -1, exp = 9; std::atomic<bool> on{false}, lost{false}; std::thread th; vector<std::pair<void *, size_t>> buf;
  int io(unsigned long r, void *a) { int e; do e = ioctl(fd, r, a); while (e < 0 && errno == EINTR); return e; }
  void set(unsigned id, int v) { v4l2_control c{id, v}; io(VIDIOC_S_CTRL, &c); }
  int get(unsigned id) { v4l2_control c{id, -1}; io(VIDIOC_G_CTRL, &c); return c.value; }
  bool fail(const char *w) { error = string(w) + " (" + strerror(errno) + ")"; for (auto &b : buf) munmap(b.first, b.second); buf.clear(); if (fd >= 0) close(fd); fd = -1; return false; }
  void loop() { double t0 = mono_ms(); long n0 = 0, seq = 0; while (on) { double t = mono_ms(); if (t - t0 > 1000) { fps = (frames - n0) * 1e3 / (t - t0); n0 = frames; t0 = t; }
      pollfd p{fd, POLLIN, 0}; if (poll(&p, 1, 100) <= 0) continue; v4l2_buffer b{}; b.type = CAP; b.memory = V4L2_MEMORY_MMAP; if (io(VIDIOC_DQBUF, &b)) { if (errno == EAGAIN) continue; lost = true; error = "unplugged"; fps = 0; return; }
      t = mono_ms(); const uint8_t *d = (const uint8_t *)buf[b.index].first; bool ok = !(b.flags & V4L2_BUF_FLAG_ERROR) && b.bytesused > 100 && d[0] == 0xFF && d[1] == 0xD8; Shot s; if (ok) s.jpg = std::make_shared<const vector<uint8_t>>(d, d + b.bytesused); io(VIDIOC_QBUF, &b);
      if (!ok) { bad++; continue; } s.ts = t; s.seq = ++seq; frames++; last = t; if (sink) sink(std::move(s)); } } };

// firmware/trigger_nano over serial: a tty if the kernel has one (PC, Pi), else the CH340 chip directly over usbfs (Android has no driver for it)
class Nano {
 public:
  string error, banner; ~Nano() { close_(); }
  bool open_() {
    close_(); error = "not plugged in"; for (auto &n : ls("/dev")) if (!n.compare(0, 6, "ttyUSB") || !n.compare(0, 6, "ttyACM")) { fd = open(("/dev/" + n).c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC); if (fd < 0) { error = n + ": " + strerror(errno); continue; } termios t{}; tcgetattr(fd, &t); cfmakeraw(&t); cfsetspeed(&t, B115200); t.c_cflag |= CLOCAL | CREAD; tcsetattr(fd, TCSANOW, &t); usb = false; break; }
    if (fd < 0 && !open_ch340()) return false;
    double end = mono_ms() + (usb ? 0 : 3000); while (mono_ms() < end && banner.find('\n') == string::npos) banner += rx(100);           // a serial driver's open resets the Nano; it introduces itself after the bootloader
    if (usb) banner = cmd("?");                                                                                                         // our own CH340 open doesn't reset it (no DTR): just ask
    if (banner.find("scanner sync") == string::npos) { string s = cmd("?"); if (s.find("Hz") == string::npos) { error = "answers, but isn't running trigger_nano (or no answer)"; close_(); return false; } }
    error.clear(); return true; }
  bool ok() const { return fd >= 0; }
  string cmd(const string &c) { if (fd < 0) return ""; rx(0); if (!tx(c + "\n")) { error = "lost"; close_(); return ""; } string s; double end = mono_ms() + 500; while (mono_ms() < end && s.find('\n') == string::npos) s += rx(50); if (s.empty()) error = "no reply"; return s.substr(0, s.find('\r')); }
  void close_() { if (fd < 0) return; if (usb) { int i = 0; ioctl(fd, USBDEVFS_RELEASEINTERFACE, &i); } close(fd); fd = -1; banner.clear(); }
 private:
  int fd = -1; bool usb = false;
  bool ctl(uint8_t rt, uint8_t rq, uint16_t v, uint16_t i, void *d = nullptr, uint16_t n = 0) { usbdevfs_ctrltransfer c{}; c.bRequestType = rt; c.bRequest = rq; c.wValue = v; c.wIndex = i; c.wLength = n; c.timeout = 500; c.data = d; return ioctl(fd, USBDEVFS_CONTROL, &c) >= 0; }
  bool open_ch340() {
    for (auto &n : ls("/sys/bus/usb/devices")) { string d = "/sys/bus/usb/devices/" + n; if (word(d + "/idVendor") != "1a86" || (word(d + "/idProduct") != "7523" && word(d + "/idProduct") != "5523")) continue;
      char p[64]; snprintf(p, sizeof p, "/dev/bus/usb/%03d/%03d", atoi(word(d + "/busnum").c_str()), atoi(word(d + "/devnum").c_str())); fd = open(p, O_RDWR | O_CLOEXEC); if (fd < 0) { error = string("CH340: ") + strerror(errno); return false; } usb = true; int i = 0; if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &i)) { error = string("CH340 busy: ") + strerror(errno); close(fd); fd = -1; return false; }
      uint8_t v[2]; bool ok = ctl(0xC0, 0x5F, 0, 0, v, 2) && ctl(0x40, 0xA1, 0, 0) && ctl(0x40, 0x9A, 0x1312, 0xCC83) && ctl(0x40, 0x9A, 0x2518, 0x00C3) && ctl(0x40, 0xA4, 0xFFFF, 0);     // as Linux ch341.c: init, 115200 baud, 8N1; DTR/RTS left off: no reset, so waking the rig takes no 2-3 s bootloader wait + RTS
      if (!ok) { error = string("CH340 setup: ") + strerror(errno); close_(); return false; } return true; }
    return false; }
  bool tx(const string &s) { if (!usb) return write(fd, s.data(), s.size()) == (ssize_t)s.size(); usbdevfs_bulktransfer b{}; b.ep = 0x02; b.len = s.size(); b.timeout = 500; b.data = (void *)s.data(); return ioctl(fd, USBDEVFS_BULK, &b) == (int)s.size(); }
  string rx(int ms) { char d[256]; ssize_t n; if (usb) { usbdevfs_bulktransfer b{}; b.ep = 0x82; b.len = 32; b.timeout = std::max(ms, 5); b.data = d; n = ioctl(fd, USBDEVFS_BULK, &b); } else { pollfd p{fd, POLLIN, 0}; if (poll(&p, 1, ms) <= 0) return ""; n = read(fd, d, sizeof d); } return n > 0 ? string(d, n) : ""; } };

// Same folder layout as tools/realscan.py --record, so every PC tool reads phone scans as they are.
class Recorder {
 public:
  string dir; std::atomic<long> n{0}, lost{0}; std::atomic<bool> full{false}; ~Recorder() { stop(); }
  static void own(const string &p) { if (!p.compare(0, 12, "/data/media/")) { [[maybe_unused]] int e = chown(p.c_str(), 1023, 1023); } }          // media_rw: files show up in the phone's own file manager
  static bool mkdirs(const string &p) { for (size_t i = 1; i <= p.size(); i++) if (i == p.size() || p[i] == '/') { string s = p.substr(0, i); if (!mkdir(s.c_str(), 0775)) own(s); else if (errno != EEXIST) return false; } return true; }
  static double free_gb(const string &p) { struct statvfs s; return statvfs(p.c_str(), &s) ? 0 : s.f_bavail * (double)s.f_frsize / 1e9; }
  bool start(const string &d, bool interleave, int rate, int exp) {
    stop(); dir = d; n = lost = 0; full = false; quit = false; if (!mkdirs(d + "/raw/A") || !mkdirs(d + "/raw/B")) return false; FILE *m = fopen((d + "/raw/meta.json").c_str(), "w"); if (!m) return false; fprintf(m, "{\"interleave\": %s, \"rate\": %d, \"exp\": %d}", interleave ? "true" : "false", rate, exp); fclose(m); own(d + "/raw/meta.json");
    idx = fopen((d + "/raw/frames.csv").c_str(), "w"); if (!idx) return false; own(d + "/raw/frames.csv"); th = std::thread([this] { trk::pin(trk::cores().all); loop(); }); return true; }
  void push(int c, const Shot &s) { std::lock_guard<std::mutex> l(m); if (!th.joinable() || quit) return; if (q.size() > 600) { lost++; return; } q.push_back({c, s}); cv.notify_one(); }        // ~6 s of both cameras
  void stop() { { std::lock_guard<std::mutex> l(m); quit = true; cv.notify_one(); } if (th.joinable()) th.join(); if (idx) fclose(idx); idx = nullptr; }
 private:
  std::mutex m; std::condition_variable cv; std::deque<std::pair<int, Shot>> q; std::thread th; bool quit = false; FILE *idx = nullptr;
  void loop() { for (long k = 0;; k++) { std::pair<int, Shot> s; { std::unique_lock<std::mutex> l(m); cv.wait(l, [&] { return quit || !q.empty(); }); if (q.empty()) return; s = std::move(q.front()); q.pop_front(); }
      if (k % 200 == 0) full = free_gb(dir) < 2; if (full) { lost++; continue; } char f[40]; snprintf(f, sizeof f, "%07ld.jpg", s.second.seq); string p = dir + "/raw/" + "AB"[s.first] + "/" + f; int h = open(p.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0664); auto &j = *s.second.jpg; bool ok = h >= 0 && write(h, j.data(), j.size()) == (ssize_t)j.size(); if (h >= 0) close(h); if (!ok) { lost++; continue; }
      own(p); fprintf(idx, "%c,%ld,%.3f,%s\n", "AB"[s.first], s.second.seq, s.second.ts, f); n++; } } };

// A recording standing in for the cameras (pace <= 0: as fast as the scanner takes them).
class Playback {
 public:
  long total = 0; ~Playback() { on = false; if (th.joinable()) th.join(); }
  bool start(const string &raw, double pace, long limit, std::function<void(int, Shot)> sink, std::function<void()> end) {
    struct R { int c; long seq; double ts; string f; }; vector<R> v; FILE *h = fopen((raw + "/frames.csv").c_str(), "r"); if (!h) return false; char c, f[64]; long s; double t; while (fscanf(h, " %c,%ld,%lf,%63s", &c, &s, &t, f) == 4) v.push_back({c == 'B', s, t, f}); fclose(h); if (limit > 0 && v.size() > (size_t)limit * 2) v.resize(limit * 2); total = v.size() / 2; if (v.empty()) return false;
    on = true; th = std::thread([=, this] { trk::pin(trk::cores().all); double t0 = mono_ms(), r = pace > 0 ? 50 / pace : 0, shift = t0 - v[0].ts; for (auto &q : v) { if (!on) break; if (r > 0) sleep_ms(t0 + (q.ts - v[0].ts) * r - mono_ms()); string b = slurp(raw + "/" + "AB"[q.c] + "/" + q.f); if (b.empty()) continue; Shot s; s.ts = q.ts + shift; s.seq = q.seq; s.jpg = std::make_shared<const vector<uint8_t>>(b.begin(), b.end()); sink(q.c, std::move(s)); } end(); }); return true; }
 private: std::thread th; std::atomic<bool> on{false}; };
}  // namespace rig
