// macOS: work in progress. The Nano works (plain serial, macOS has a CH340 driver since 10.14); the cameras don't yet:
// AVFoundation gives no access to their UVC controls (manual exposure, trigger mode), so they'll need IOKit USB control
// requests to the camera's control interface. Until then find_cams() reports none and the page says so. Included by rig.hpp.
#pragma once
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace rig {
inline vector<CamInfo> find_cams() { return {}; }

class Cam {
 public:
  CamInfo info; string error = "cameras aren't supported on macOS yet", notes; std::atomic<long> frames{0}, bad{0}; std::atomic<double> last{0}, fps{0}; std::function<void(Shot)> sink;
  bool start(int, int, bool) { return false; }
  void exposure(int) {}
  void stop() {}
  bool alive() const { return false; }
};

// firmware/trigger_nano over /dev/cu.* (cu, not tty: tty waits for carrier detect)
class Nano {
 public:
  string error, banner; ~Nano() { close_(); }
  bool open_() {
    close_(); error = "not plugged in";
    for (auto &n : ls("/dev")) if (!n.compare(0, 15, "cu.wchusbserial") || !n.compare(0, 12, "cu.usbserial") || !n.compare(0, 12, "cu.usbmodem")) {
      fd = open(("/dev/" + n).c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK); if (fd < 0) { error = n + ": " + strerror(errno); continue; }
      termios t{}; tcgetattr(fd, &t); cfmakeraw(&t); cfsetspeed(&t, B115200); t.c_cflag |= CLOCAL | CREAD; tcsetattr(fd, TCSANOW, &t); break; }
    if (fd < 0) return false;
    double end = mono_ms() + 3000; while (mono_ms() < end && banner.find('\n') == string::npos) banner += rx(100);       // opening resets the Nano: it introduces itself after the bootloader
    if (banner.find("scanner sync") == string::npos) { string s = cmd("?"); if (s.find("Hz") == string::npos) { error = "answers, but isn't running trigger_nano (or no answer)"; close_(); return false; } }
    error.clear(); return true; }
  bool ok() const { return fd >= 0; }
  string cmd(const string &c) { if (fd < 0) return ""; rx(0); string l = c + "\n"; if (write(fd, l.data(), l.size()) != (ssize_t)l.size()) { error = "lost"; close_(); return ""; } string s; double end = mono_ms() + 500; while (mono_ms() < end && s.find('\n') == string::npos) s += rx(50); if (s.empty()) error = "no reply"; return s.substr(0, s.find('\r')); }
  void close_() { if (fd >= 0) close(fd); fd = -1; banner.clear(); }
 private:
  int fd = -1;
  string rx(int ms) { char d[256]; pollfd p{fd, POLLIN, 0}; if (poll(&p, 1, ms) <= 0) return ""; ssize_t n = read(fd, d, sizeof d); return n > 0 ? string(d, n) : ""; }
};
}  // namespace rig
