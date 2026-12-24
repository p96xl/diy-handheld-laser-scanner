// Cameras + Nano on Linux (PC, Pi) and Android: V4L2 directly; the Nano through a tty, or through usbfs when the kernel has no
// CH340 driver (Android). Included by rig.hpp.
#pragma once
#include <dirent.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#include "rig_uvc.hpp"

namespace rig {
inline vector<CamInfo> find_cams() {
  if (!usb_socket().empty()) { vector<CamInfo> v; for (auto &d : app_devices()) if (d.kind == "cam") v.push_back({"fd:" + std::to_string(d.fd), port_of(d.name), "USB camera (no root)"}); std::sort(v.begin(), v.end(), [](const CamInfo &a, const CamInfo &b) { return a.port < b.port; }); return v; }   // Android without root: the app's devices
  vector<CamInfo> v; for (auto &n : ls("/sys/class/video4linux")) { if (n.compare(0, 5, "video")) continue; string d = "/sys/class/video4linux/" + n + "/device"; char p[4096]; if (!realpath((d + "/driver").c_str(), p) || !strstr(p, "uvcvideo") || !realpath(d.c_str(), p)) continue; string s = p, id = s.substr(s.rfind('/') + 1);
    int f = open(("/dev/" + n).c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC); if (f < 0) continue; v4l2_format q{}; q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; bool ok = !ioctl(f, VIDIOC_G_FMT, &q); close(f); if (ok) v.push_back({n, id.substr(0, id.find(':')), word("/sys/class/video4linux/" + n + "/name")}); }
  std::sort(v.begin(), v.end(), [](const CamInfo &a, const CamInfo &b) { return a.port < b.port; });
  vector<CamInfo> ours; for (auto &c : v) { string d = "/sys/bus/usb/devices/" + c.port; if (word(d + "/idVendor") == "0c45" && word(d + "/idProduct") == "636d") ours.push_back(c); }     // the scanner's cameras (innomaker U20CAM), not a laptop's own webcam
  return ours.empty() ? v : ours; }

class Cam {
 public:
  CamInfo info; string error, notes; std::atomic<long> frames{0}, bad{0}; std::atomic<double> last{0}, fps{0}; std::function<void(Shot)> sink;
  ~Cam() { stop(); }
  bool start(int fps_, int exp_, bool trig) {                      // exp in 0.1 ms
    if (!info.node.compare(0, 3, "fd:")) { uvc = std::make_unique<Uvc>(atoi(info.node.c_str() + 3), Uvc::Out{frames, bad, last, fps, sink, error, notes}); return uvc->start(fps_, exp_, trig); }   // no root: our own UVC streaming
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
  void exposure(int e) { if (uvc) { uvc->exposure(e); return; } exp = e; force(V4L2_CID_EXPOSURE_ABSOLUTE, e, e + 1); }
  int exposure_now() { return get(V4L2_CID_EXPOSURE_ABSOLUTE); }
  bool trigger(bool t) { if (uvc) return uvc->trigger(t); for (int i = 0; i < 5; i++) { set(V4L2_CID_FOCUS_AUTO, !t); sleep_ms(50); set(V4L2_CID_FOCUS_AUTO, t); if (get(V4L2_CID_FOCUS_AUTO) == t) return true; sleep_ms(100); } error = "trigger mode didn't stick"; return false; }   // write the opposite first: the driver can report a stale value
  void stop() { if (uvc) { uvc->stop(); uvc.reset(); return; } on = false; if (th.joinable()) th.join(); if (fd >= 0) { int t = CAP; io(VIDIOC_STREAMOFF, &t); set(V4L2_CID_FOCUS_AUTO, 0); for (auto &b : buf) munmap(b.first, b.second); buf.clear(); close(fd); fd = -1; } }
  bool alive() const { return uvc ? uvc->alive() : on && !lost; }
 private:
  std::unique_ptr<Uvc> uvc;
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
    if (fd < 0 && !usb_socket().empty()) { for (auto &d : app_devices()) if (d.kind == "nano") { fd = dup(d.fd); if (!init_ch340()) return false; break; } if (fd < 0) return false; }   // no root: the app's CH340
    else if (fd < 0 && !open_ch340()) return false;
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
      char p[64]; snprintf(p, sizeof p, "/dev/bus/usb/%03d/%03d", atoi(word(d + "/busnum").c_str()), atoi(word(d + "/devnum").c_str())); fd = open(p, O_RDWR | O_CLOEXEC); if (fd < 0) { error = string("CH340: ") + strerror(errno); return false; } return init_ch340(); }
    return false; }
  bool init_ch340() {                                                // on an open usbfs fd (ours, or the one the app handed over)
    { usb = true; int i = 0; if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &i) && errno != EBUSY) { error = string("CH340 busy: ") + strerror(errno); close(fd); fd = -1; return false; }
      uint8_t v[2]; bool ok = ctl(0xC0, 0x5F, 0, 0, v, 2) && ctl(0x40, 0xA1, 0, 0) && ctl(0x40, 0x9A, 0x1312, 0xCC83) && ctl(0x40, 0x9A, 0x2518, 0x00C3) && ctl(0x40, 0xA4, 0xFFFF, 0);     // as Linux ch341.c: init, 115200 baud, 8N1; DTR/RTS left off: no reset, so waking the rig takes no 2-3 s bootloader wait + RTS
      if (!ok) { error = string("CH340 setup: ") + strerror(errno); close_(); return false; } return true; } }
  bool tx(const string &s) { if (!usb) return write(fd, s.data(), s.size()) == (ssize_t)s.size(); usbdevfs_bulktransfer b{}; b.ep = 0x02; b.len = s.size(); b.timeout = 500; b.data = (void *)s.data(); return ioctl(fd, USBDEVFS_BULK, &b) == (int)s.size(); }
  string rx(int ms) { char d[256]; ssize_t n; if (usb) { usbdevfs_bulktransfer b{}; b.ep = 0x82; b.len = 32; b.timeout = std::max(ms, 5); b.data = d; n = ioctl(fd, USBDEVFS_BULK, &b); } else { pollfd p{fd, POLLIN, 0}; if (poll(&p, 1, ms) <= 0) return ""; n = read(fd, d, sizeof d); } return n > 0 ? string(d, n) : ""; } };

}  // namespace rig
