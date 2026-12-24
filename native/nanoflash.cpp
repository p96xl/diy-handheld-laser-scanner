// nanoflash: put a new trigger_nano firmware on the Nano over its USB serial port, from the phone or any Linux box,
// without avrdude. Talks the Arduino bootloader's STK500v1 protocol: reset via DTR, sync, write 128-byte pages,
// read every page back to verify, leave. The bootloader itself is never touched, so a failed run can simply be retried.
//   nanoflash usb firmware.hex [baud]               the CH340 straight over USB (phones: no serial driver; needs root)
//   nanoflash /dev/ttyUSB0 firmware.hex [baud]      through a serial driver
//   baud: 57600 (old bootloader, default) or 115200 (new bootloader)
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <vector>
#include <dirent.h>
#include <linux/usbdevice_fs.h>

static int fd = -1; static bool usb = false; static std::vector<uint8_t> rbuf;
static bool ctl(uint8_t rt, uint8_t rq, uint16_t v, uint16_t i) { usbdevfs_ctrltransfer c{}; c.bRequestType = rt; c.bRequest = rq; c.wValue = v; c.wIndex = i; c.timeout = 500; return ioctl(fd, USBDEVFS_CONTROL, &c) >= 0; }
static std::string word(const std::string &p) { FILE *f = fopen(p.c_str(), "r"); if (!f) return ""; char b[64] = {0}; if (!fgets(b, sizeof b, f)) b[0] = 0; fclose(f); std::string s = b; while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back(); return s; }
// CH340 registers as Linux ch341.c computes them: 57600 -> 0x9883, 115200 -> 0xCC83 (divisor | prescaler | bit 7), 8N1 = 0xC3
static bool ch340_open(int baud) {
  DIR *d = opendir("/sys/bus/usb/devices"); if (!d) return false; dirent *e; std::string dev;
  while ((e = readdir(d))) { std::string b = std::string("/sys/bus/usb/devices/") + e->d_name; if (word(b + "/idVendor") == "1a86" && (word(b + "/idProduct") == "7523" || word(b + "/idProduct") == "5523")) { char p[64]; snprintf(p, sizeof p, "/dev/bus/usb/%03d/%03d", atoi(word(b + "/busnum").c_str()), atoi(word(b + "/devnum").c_str())); dev = p; break; } }
  closedir(d); if (dev.empty()) { fprintf(stderr, "no CH340 (Nano) on USB\n"); return false; }
  fd = open(dev.c_str(), O_RDWR); if (fd < 0) { fprintf(stderr, "%s: %s\n", dev.c_str(), strerror(errno)); return false; }
  usbdevfs_ioctl dc{}; dc.ifno = 0; dc.ioctl_code = USBDEVFS_DISCONNECT; ioctl(fd, USBDEVFS_IOCTL, &dc);             // a serial driver, if any, lets go
  int i = 0; if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &i)) { fprintf(stderr, "CH340 busy (is the scanner running?): %s\n", strerror(errno)); return false; }
  usb = true; return ctl(0x40, 0xA1, 0, 0) && ctl(0x40, 0x9A, 0x1312, baud == 115200 ? 0xCC83 : 0x9883) && ctl(0x40, 0x9A, 0x2518, 0x00C3); }
static void lines(bool on) { if (usb) ctl(0x40, 0xA4, on ? 0xFF9F : 0xFFFF, 0); else { int bits = TIOCM_DTR | TIOCM_RTS; ioctl(fd, on ? TIOCMBIS : TIOCMBIC, &bits); } }   // DTR + RTS (CH340: active low bits)
static void sleep_ms(int ms) { timespec t{ms / 1000, (ms % 1000) * 1000000L}; nanosleep(&t, nullptr); }
static bool tx(const std::vector<uint8_t> &b) { if (usb) { for (size_t o = 0; o < b.size(); o += 32) { usbdevfs_bulktransfer t{}; t.ep = 0x02; t.len = std::min<size_t>(32, b.size() - o); t.timeout = 1000; t.data = (void *)(b.data() + o); if (ioctl(fd, USBDEVFS_BULK, &t) != (int)t.len) return false; } return true; } size_t o = 0; while (o < b.size()) { ssize_t n = write(fd, b.data() + o, b.size() - o); if (n <= 0) return false; o += n; } return true; }
static int rx(uint8_t *b, int n, int ms) {               // read exactly n bytes (or time out): returns how many came
  int got = 0; timespec t0; clock_gettime(CLOCK_MONOTONIC, &t0);
  while (got < n) { ssize_t k;
    if (usb) { if (rbuf.empty()) { uint8_t d[32]; usbdevfs_bulktransfer t{}; t.ep = 0x82; t.len = 32; t.timeout = 20; t.data = d; int r = ioctl(fd, USBDEVFS_BULK, &t); if (r > 0) rbuf.insert(rbuf.end(), d, d + r); } k = std::min<int>(n - got, rbuf.size()); if (k > 0) { memcpy(b + got, rbuf.data(), k); rbuf.erase(rbuf.begin(), rbuf.begin() + k); } }
    else k = read(fd, b + got, n - got); if (k > 0) { got += k; continue; } timespec t; clock_gettime(CLOCK_MONOTONIC, &t); if ((t.tv_sec - t0.tv_sec) * 1000 + (t.tv_nsec - t0.tv_nsec) / 1000000 > ms) break; sleep_ms(2); }
  return got; }
static int rx(uint8_t *b, int n, int ms);
static void drain() { rbuf.clear(); uint8_t b[256]; if (usb) { while (rx(b, 32, 30) > 0) {} rbuf.clear(); } else while (read(fd, b, sizeof b) > 0) {} }
static bool cmd(std::vector<uint8_t> c, uint8_t *reply = nullptr, int rn = 0) {   // c + CRC_EOP; expect INSYNC, rn bytes, OK
  c.push_back(0x20); if (!tx(c)) return false; uint8_t h; if (rx(&h, 1, 600) != 1 || h != 0x14) return false;
  if (rn && rx(reply, rn, 600) != rn) return false; uint8_t e; return rx(&e, 1, 600) == 1 && e == 0x10; }

static bool load_hex(const char *path, std::vector<uint8_t> &img) {
  FILE *f = fopen(path, "r"); if (!f) return false; char line[600]; uint32_t base = 0;
  while (fgets(line, sizeof line, f)) {
    if (line[0] != ':') continue; auto hx = [&](int i) { unsigned v; sscanf(line + i, "%2x", &v); return (uint8_t)v; };
    uint8_t n = hx(1), type = hx(7); uint16_t addr = hx(3) << 8 | hx(5); uint8_t sum = n + (addr >> 8) + (addr & 255) + type;
    std::vector<uint8_t> d(n); for (int i = 0; i < n; i++) { d[i] = hx(9 + 2 * i); sum += d[i]; } sum += hx(9 + 2 * n); if (sum != 0) { fprintf(stderr, "bad checksum in %s\n", path); fclose(f); return false; }
    if (type == 0) { uint32_t a = base + addr; if (img.size() < a + n) img.resize(a + n, 0xFF); memcpy(img.data() + a, d.data(), n); }
    else if (type == 2) base = (d[0] << 8 | d[1]) << 4; else if (type == 4) base = (uint32_t)(d[0] << 8 | d[1]) << 16; else if (type == 1) break; }
  fclose(f); return !img.empty(); }

int main(int ac, char **av) {
  if (ac < 3) { fprintf(stderr, "usage: nanoflash /dev/ttyUSB0 firmware.hex [57600|115200]\n"); return 2; }
  std::vector<uint8_t> img; if (!load_hex(av[2], img)) { fprintf(stderr, "can't read %s\n", av[2]); return 1; }
  if (img.size() > 30720) { fprintf(stderr, "firmware too big (%zu bytes)\n", img.size()); return 1; }
  img.resize((img.size() + 127) / 128 * 128, 0xFF); int baud = ac > 3 ? atoi(av[3]) : 57600;
  if (!strcmp(av[1], "usb")) { if (!ch340_open(baud)) return 1; }
  else { fd = open(av[1], O_RDWR | O_NOCTTY | O_NONBLOCK); if (fd < 0) { fprintf(stderr, "%s: %s\n", av[1], strerror(errno)); return 1; }
    termios t{}; tcgetattr(fd, &t); cfmakeraw(&t); speed_t sp = baud == 115200 ? B115200 : B57600; cfsetispeed(&t, sp); cfsetospeed(&t, sp); t.c_cflag |= CLOCAL | CREAD; t.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS); tcsetattr(fd, TCSANOW, &t); }
  bool synced = false;
  for (int attempt = 0; attempt < 6 && !synced; attempt++) {
    lines(false); sleep_ms(250); lines(true); sleep_ms(attempt < 3 ? 60 : 200); drain();     // DTR edge = reset into the bootloader
    for (int k = 0; k < 6 && !synced; k++) { synced = cmd({0x30}); if (!synced) { sleep_ms(30); drain(); } } }
  if (!synced) { fprintf(stderr, "no answer from the bootloader at %d baud (try the other speed)\n", baud); return 1; }
  uint8_t sig[3]; if (cmd({0x75}, sig, 3)) printf("chip signature %02x %02x %02x%s\n", sig[0], sig[1], sig[2], sig[0] == 0x1e && sig[1] == 0x95 && sig[2] == 0x0f ? " (ATmega328P)" : "");
  if (!cmd({0x50})) { fprintf(stderr, "bootloader refused programming mode\n"); return 1; }
  for (size_t a = 0; a < img.size(); a += 128) {
    uint16_t w = a / 2; std::vector<uint8_t> p = {0x64, 0x00, 0x80, 'F'}; p.insert(p.end(), img.begin() + a, img.begin() + a + 128);
    if (!cmd({0x55, (uint8_t)(w & 255), (uint8_t)(w >> 8)}) || !cmd(p)) { fprintf(stderr, "write failed at 0x%04zx\n", a); return 1; } }
  printf("wrote %zu bytes, verifying\n", img.size());
  for (size_t a = 0; a < img.size(); a += 128) {
    uint16_t w = a / 2; uint8_t back[128];
    if (!cmd({0x55, (uint8_t)(w & 255), (uint8_t)(w >> 8)}) || !cmd({0x74, 0x00, 0x80, 'F'}, back, 128)) { fprintf(stderr, "read-back failed at 0x%04zx\n", a); return 1; }
    if (memcmp(back, img.data() + a, 128)) { fprintf(stderr, "verify FAILED at 0x%04zx: run it again\n", a); return 1; } }
  cmd({0x51}); lines(false); printf("verified OK, Nano restarting with the new firmware\n"); if (usb) { int i = 0; ioctl(fd, USBDEVFS_RELEASEINTERFACE, &i); } close(fd); return 0; }
