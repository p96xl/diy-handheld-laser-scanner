// Android WITHOUT root: the app gets the USB devices from Android (UsbManager: the user taps "Allow"), claims them and hands
// us their file descriptors over a local socket (--usb-socket NAME). With those we do in user space what the kernel's
// uvcvideo driver does with root: read the camera's descriptors, negotiate MJPEG 1280x800, stream it over isochronous
// transfers and set exposure / trigger mode with UVC control requests. The Nano's CH340 uses the same usbfs code as the
// rooted path. Included by rig_linux.hpp.
#pragma once
#include <sys/socket.h>
#include <sys/un.h>

namespace rig {
inline string &usb_socket() { static string s; return s; }            // set from --usb-socket; empty = normal (kernel) path

struct AppDev { int fd; string kind, name; };                         // kind "cam" / "nano", name "/dev/bus/usb/002/005"
// Ask the app for the devices: it answers "cam <name>\n" / "nano <name>\n" lines + "end\n", the fds in the same order (SCM_RIGHTS)
inline vector<AppDev> ask_app() {
  vector<AppDev> v; if (usb_socket().empty()) return v; int s = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0); if (s < 0) return v;
  sockaddr_un a{}; a.sun_family = AF_UNIX; size_t n = std::min(usb_socket().size(), sizeof a.sun_path - 2); memcpy(a.sun_path + 1, usb_socket().data(), n);   // abstract name (Java LocalServerSocket)
  timeval tv{5, 0}; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  if (connect(s, (sockaddr *)&a, offsetof(sockaddr_un, sun_path) + 1 + n) || write(s, "devices\n", 8) != 8) { close(s); return v; }
  string text; vector<int> fds;
  while (text.find("end\n") == string::npos) {
    char b[1024]; alignas(cmsghdr) char c[CMSG_SPACE(16 * sizeof(int))]; iovec io{b, sizeof b}; msghdr m{}; m.msg_iov = &io; m.msg_iovlen = 1; m.msg_control = c; m.msg_controllen = sizeof c;
    ssize_t k = recvmsg(s, &m, MSG_CMSG_CLOEXEC); if (k <= 0) break; text.append(b, k);
    for (cmsghdr *h = CMSG_FIRSTHDR(&m); h; h = CMSG_NXTHDR(&m, h)) if (h->cmsg_level == SOL_SOCKET && h->cmsg_type == SCM_RIGHTS) { int cnt = (h->cmsg_len - CMSG_LEN(0)) / sizeof(int); int *p = (int *)CMSG_DATA(h); fds.insert(fds.end(), p, p + cnt); } }
  close(s); size_t i = 0, pos = 0;
  while (pos < text.size()) { size_t e = text.find('\n', pos); if (e == string::npos) break; string l = text.substr(pos, e - pos); pos = e + 1; if (l == "end") break; size_t sp = l.find(' ');
    if (i < fds.size()) v.push_back({fds[i++], l.substr(0, sp), sp == string::npos ? "" : l.substr(sp + 1)}); }
  for (; i < fds.size(); i++) close(fds[i]); return v; }

// "2-1.4" for /dev/bus/usb/BBB/DDD if sysfs can be read (it usually can), else the device path: stable camera A / B order
inline string port_of(const string &dev) {
  int bus = 0, num = 0; if (sscanf(dev.c_str(), "/dev/bus/usb/%d/%d", &bus, &num) != 2) return dev;
  for (auto &n : ls("/sys/bus/usb/devices")) { if (n.find(':') != string::npos) continue; string d = "/sys/bus/usb/devices/" + n; if (atoi(word(d + "/busnum").c_str()) == bus && atoi(word(d + "/devnum").c_str()) == num) return n; }
  return dev; }

// the devices the app gave us, kept until one goes missing (each ask hands out fresh copies of the fds)
struct AppDevs { std::mutex m; vector<AppDev> d; bool stale = true; };
inline AppDevs &app_devs() { static AppDevs a; return a; }
inline vector<AppDev> app_devices() {
  auto &a = app_devs(); std::lock_guard<std::mutex> l(a.m); int cams = 0; for (auto &x : a.d) cams += x.kind == "cam";
  if (a.stale || cams < 2) { for (auto &x : a.d) close(x.fd); a.d = ask_app(); a.stale = false; } return a.d; }

// ---- one UVC camera on a usbfs fd
class Uvc {
 public:
  struct Out { std::atomic<long> &frames, &bad; std::atomic<double> &last, &fps; std::function<void(Shot)> &sink; string &error, &notes; };
  Uvc(int fd_, Out o_) : fd(fd_), o(o_) {}
  ~Uvc() { stop(); }
  bool start(int want_fps, int exp_, bool trig) {
    exp = exp_; if (!parse()) return false;
    for (int i : {vc_if, vs_if}) { usbdevfs_ioctl c{i, USBDEVFS_DISCONNECT, nullptr}; ioctl(fd, USBDEVFS_IOCTL, &c); int k = i; if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &k) && errno != EBUSY) return fail("camera is in use"); }   // take it from the kernel's driver while we stream
    uint8_t p[48] = {}; int len = bcd >= 0x0150 ? 48 : bcd >= 0x0110 ? 34 : 26;                    // probe / commit: MJPEG 1280x800 at the interval nearest the wanted rate
    uint32_t iv = interval_for(want_fps); p[0] = 1; p[2] = fmt; p[3] = frm; memcpy(p + 4, &iv, 4);
    if (!ctl(0x21, 0x01, 0x0100, vs_if, p, len) || !ctl(0xA1, 0x81, 0x0100, vs_if, p, len)) return fail("camera refused the video settings (probe)");
    uint32_t payload; memcpy(&payload, p + 22, 4); if (!ctl(0x21, 0x01, 0x0200, vs_if, p, len)) return fail("camera refused the video settings (commit)");
    int alt = -1, bytes = 0; for (auto &x : alts) if (x.second >= (int)payload && (alt < 0 || x.second < bytes)) { alt = x.first; bytes = x.second; }   // smallest bandwidth slot that fits
    if (alt < 0) for (auto &x : alts) if (x.second > bytes) { alt = x.first; bytes = x.second; } if (alt < 0) return fail("no streaming endpoint");
    usbdevfs_setinterface si{(unsigned)vs_if, (unsigned)alt}; if (ioctl(fd, USBDEVFS_SETINTERFACE, &si)) return fail(errno == ENOSPC ? "USB can't fit another camera (bandwidth)" : "can't start streaming");
    psize = bytes; char b[96]; snprintf(b, sizeof b, "UVC %x.%02x, 1280x800 MJPEG %.0f fps, %d B/microframe", bcd >> 8, bcd & 0xFF, 1e7 / iv, bytes); o.notes = b;
    // transfers as big as the kernel will take (each needs one contiguous kernel block: big ones can fail on a busy phone, then halve):
    // fewer, bigger transfers = fewer wake-ups and system calls = less battery
    for (npkt = 32; npkt >= 8; npkt /= 2) { if (queue()) break; for (auto *u : urbs) ioctl(fd, USBDEVFS_DISCARDURB, u); reap_all(); for (auto *u : urbs) { free(u->buffer); free(u); } urbs.clear(); outstanding = 0; if (npkt == 8) return fail("can't queue USB transfers"); }
    o.notes += ", " + std::to_string(npkt) + " packets per transfer";
    on = true; th = std::thread([this] { trk::pin(trk::cores().all); loop(); });
    sleep_ms(200); controls(); trigger(trig); return true; }
  void controls() {
    ct(0x02, 1, 1); ct(0x03, 0, 1); ct(0x04, exp + 1, 4); sleep_ms(20); ct(0x04, exp, 4);                 // AE mode manual, no auto priority, exposure (0.1 ms units)
    pu(0x04, 0, 2); pu(0x08, 0, 2); pu(0x0B, 0, 1); pu(0x01, 0, 2); pu(0x05, 0, 1);                      // gain, sharpness, auto WB off, backlight comp, anti-flicker off
    uint8_t ae = 0, ex[4] = {}; bool a = get(0, cam_id, 0x02, &ae, 1), e = get(0, cam_id, 0x04, ex, 4); uint32_t ev; memcpy(&ev, ex, 4); char b[120];
    snprintf(b, sizeof b, "; camera terminal %d, unit %d: AE mode %s%d, exposure %s%u", cam_id, pu_id, a ? "" : "(read failed) ", ae, e ? "" : "(read failed) ", ev); o.notes += b; }
  void exposure(int e) { exp = e; ct(0x04, e + 1, 4); sleep_ms(20); ct(0x04, e, 4); }
  bool trigger(bool t) { for (int i = 0; i < 5; i++) { ct(0x08, !t, 1); sleep_ms(50); ct(0x08, t, 1); uint8_t v = 2; if (get(0x02 /*CT unit*/, cam_id, 0x08, &v, 1) && v == t) return true; sleep_ms(100); } o.error = "trigger mode didn't stick"; return false; }   // these boards: trigger = "focus, auto"
  void stop() {
    on = false; for (auto *u : urbs) ioctl(fd, USBDEVFS_DISCARDURB, u);                         // the reaping thread sees them come back and ends
    if (th.joinable()) th.join(); else reap_all();
    if (vs_if >= 0 && !urbs.empty()) { ct(0x08, 0, 1); usbdevfs_setinterface si{(unsigned)vs_if, 0}; ioctl(fd, USBDEVFS_SETINTERFACE, &si); }   // free running + stream off
    for (auto *u : urbs) { free(u->buffer); free(u); } urbs.clear();
    if (vs_if >= 0) for (int i : {vs_if, vc_if}) { int k = i; ioctl(fd, USBDEVFS_RELEASEINTERFACE, &k); usbdevfs_ioctl c{i, USBDEVFS_CONNECT, nullptr}; ioctl(fd, USBDEVFS_IOCTL, &c); } }   // give it back to the kernel's driver (root mode, other apps)
  bool alive() const { return on && !lost; }

  // what the camera offers, from its descriptors (usbfs read() returns the device + configuration descriptors)
  bool parse(const uint8_t *b = nullptr, size_t n = 0) {
    vector<uint8_t> own; if (!b) { own.resize(65536); lseek(fd, 0, SEEK_SET); ssize_t k = read(fd, own.data(), own.size()); if (k < 18) return fail("can't read the camera's descriptors"); own.resize(k); b = own.data(); n = own.size(); }
    int cur_if = -1, cur_alt = 0, cur_sub = 0; bool in_mjpeg = false; size_t i = b[0] == 18 && b[1] == 1 ? 18 : 0;
    while (i + 2 <= n) { uint8_t L = b[i], t = b[i + 1]; if (L < 2 || i + L > n) break; const uint8_t *d = b + i;
      if (t == 4 && L >= 9) { cur_if = d[2]; cur_alt = d[3]; cur_sub = d[5] == 0x0E ? d[6] : 0; if (cur_sub == 1) vc_if = cur_if; if (cur_sub == 2 && vs_if < 0) vs_if = cur_if; }
      else if (t == 0x24 && cur_sub == 1 && L >= 3) { if (d[2] == 1 && L >= 5) bcd = d[3] | d[4] << 8; if (d[2] == 2 && L >= 8 && (d[4] | d[5] << 8) == 0x0201) cam_id = d[3]; if (d[2] == 5 && L >= 4) pu_id = d[3]; }
      else if (t == 0x24 && cur_sub == 2 && cur_if == vs_if && cur_alt == 0 && L >= 3) {
        if (d[2] == 6 && L >= 4) { in_mjpeg = true; fmt = d[3]; } else if (d[2] == 4 || d[2] == 0x10) in_mjpeg = false;           // MJPEG format; uncompressed / frame-based end it
        else if (d[2] == 7 && in_mjpeg && L >= 26 && (d[5] | d[6] << 8) == 1280 && (d[7] | d[8] << 8) == 800) { frm = d[3]; ivs.clear(); int k = d[25];
          if (k == 0 && L >= 38) { uint32_t lo, hi; memcpy(&lo, d + 26, 4); memcpy(&hi, d + 30, 4); ivs = {lo, hi}; } else for (int j = 0; j < k && 26 + 4 * j + 4 <= L; j++) { uint32_t x; memcpy(&x, d + 26 + 4 * j, 4); ivs.push_back(x); } } }
      else if (t == 5 && L >= 7 && cur_if == vs_if && cur_alt > 0 && (d[3] & 3) == 1 && (d[2] & 0x80)) { ep = d[2]; int mp = d[4] | d[5] << 8; alts.push_back({cur_alt, (mp & 0x7FF) * (1 + ((mp >> 11) & 3))}); }
      i += L; }
    if (vc_if < 0 || vs_if < 0) return fail("not a UVC camera"); if (!fmt || !frm) return fail("no 1280x800 MJPEG mode"); if (alts.empty()) return fail("no isochronous streaming endpoint"); if (!cam_id) cam_id = 1;
    return true; }
  // payload assembly (public for tests): each isochronous packet starts with a UVC header; FID flips / EOF ends a frame
  void packet(const uint8_t *p, int n) {
    if (n < 2 || p[0] < 2 || p[0] > n) return; uint8_t h = p[0], f = p[1]; int fid = f & 1;
    if (fid != last_fid && !frame.empty()) finish(); last_fid = fid; if (f & 0x40) err = true; frame.insert(frame.end(), p + h, p + n); if (f & 2) finish(); }
  int fmt = 0, frm = 0, vc_if = -1, vs_if = -1, cam_id = 0, pu_id = 0, bcd = 0x0100, ep = 0; vector<uint32_t> ivs; vector<std::pair<int, int>> alts;

 private:
  static constexpr int NURB = 12;
  int fd, exp = 9, psize = 0, last_fid = -1, npkt = 32, outstanding = 0; Out o; std::atomic<bool> on{false}, lost{false}; std::thread th; vector<usbdevfs_urb *> urbs; vector<uint8_t> frame; bool err = false; double t0 = 0; long n0 = 0, seq = 0;
  uint32_t interval_for(int f) const { uint32_t want = 10000000 / std::max(f, 1); if (ivs.size() == 2 && ivs[0] < ivs[1]) return std::clamp(want, ivs[0], ivs[1]); uint32_t best = ivs.empty() ? want : ivs[0]; for (auto x : ivs) if (std::labs((long)x - (long)want) < std::labs((long)best - (long)want)) best = x; return best; }
  bool ctl(uint8_t rt, uint8_t rq, uint16_t v, uint16_t idx, void *d, uint16_t n) { usbdevfs_ctrltransfer c{}; c.bRequestType = rt; c.bRequest = rq; c.wValue = v; c.wIndex = idx; c.wLength = n; c.timeout = 1000; c.data = d; return ioctl(fd, USBDEVFS_CONTROL, &c) >= 0; }
  bool set(int unit, int cs, uint32_t v, int n) { uint8_t b[4]; memcpy(b, &v, 4); return ctl(0x21, 0x01, cs << 8, unit << 8 | vc_if, b, n); }
  bool get(int, int unit, int cs, uint8_t *v, int n) { return ctl(0xA1, 0x81, cs << 8, unit << 8 | vc_if, v, n); }
  bool ct(int cs, uint32_t v, int n) { return set(cam_id, cs, v, n); }
  bool pu(int cs, uint32_t v, int n) { return pu_id && set(pu_id, cs, v, n); }
  bool fail(const string &w) { o.error = w + (errno ? string(" (") + strerror(errno) + ")" : ""); if (errno == ENODEV) app_devs().stale = true; stop(); return false; }
  void finish() { double t = mono_ms(); bool ok = !err && frame.size() > 100 && frame[0] == 0xFF && frame[1] == 0xD8; if (ok) { Shot s; s.ts = t; s.seq = ++seq; s.jpg = std::make_shared<const vector<uint8_t>>(frame.begin(), frame.end()); o.frames++; o.last = t; if (o.sink) o.sink(std::move(s)); } else o.bad++; frame.clear(); err = false; }
  bool queue() {
    for (int i = 0; i < NURB; i++) { auto *u = (usbdevfs_urb *)calloc(1, sizeof(usbdevfs_urb) + npkt * sizeof(usbdevfs_iso_packet_desc)); u->type = USBDEVFS_URB_TYPE_ISO; u->endpoint = ep; u->flags = USBDEVFS_URB_ISO_ASAP; u->buffer = malloc(npkt * psize); u->buffer_length = npkt * psize; u->number_of_packets = npkt;
      for (int k = 0; k < npkt; k++) u->iso_frame_desc[k].length = psize; urbs.push_back(u); if (ioctl(fd, USBDEVFS_SUBMITURB, u)) return false; outstanding++; }
    return true; }
  void reap_all() { for (int i = 0; i < 400 && outstanding > 0; i++) { void *p = nullptr; if (!ioctl(fd, USBDEVFS_REAPURBNDELAY, &p)) { outstanding--; continue; } if (errno != EAGAIN) break; sleep_ms(2); } }
  void loop() {                                                                                    // blocks until a transfer completes: no polling
    t0 = mono_ms(); frame.reserve(1 << 16);
    while (outstanding > 0) { usbdevfs_urb *u = nullptr; if (ioctl(fd, USBDEVFS_REAPURB, &u)) { if (errno == EINTR) continue; if (errno == ENODEV) { lost = true; o.error = "unplugged"; o.fps = 0; app_devs().stale = true; } outstanding = 0; return; }
      outstanding--; double t = mono_ms(); if (t - t0 > 1000) { o.fps = (o.frames - n0) * 1e3 / (t - t0); n0 = o.frames; t0 = t; }
      if (!on) continue;
      const uint8_t *b = (const uint8_t *)u->buffer; for (int k = 0; k < u->number_of_packets; k++) { auto &d = u->iso_frame_desc[k]; if (d.status == 0 && d.actual_length) packet(b + (size_t)k * psize, d.actual_length); }
      u->status = 0; u->actual_length = 0; if (ioctl(fd, USBDEVFS_SUBMITURB, u)) { if (errno == ENODEV) { lost = true; o.error = "unplugged"; app_devs().stale = true; } } else outstanding++; } }
};
}  // namespace rig
