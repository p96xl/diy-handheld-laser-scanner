// Stream ALL plugged-in USB cameras at once (rooted phone or any Linux) and show the USB bandwidth each one reserves.
//   v4lboth [seconds per step] [fps ...]      default: 3 s at 120 60 30
// One USB 2.0 bus can reserve ~6000 bytes per 125 us microframe (80%) for video in total.
// Exposure is set to 0.9 ms during the test, then put back.
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#define MAXC 4
#define NB 6
typedef struct { int fd, on, n, bad, ex0, ae0; char node[16]; void *buf[NB]; size_t len[NB]; long bytes; double first, last, gap; } Cam;
static Cam cam[MAXC]; static int nc;
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static int xio(int fd, unsigned long r, void *a) { int e; do e = ioctl(fd, r, a); while (e < 0 && errno == EINTR); return e; }
static int getc_(int fd, unsigned id) { struct v4l2_control c = {.id = id}; return xio(fd, VIDIOC_G_CTRL, &c) ? -1 : c.value; }
static int setc_(int fd, unsigned id, int v) { struct v4l2_control c = {.id = id, .value = v}; return xio(fd, VIDIOC_S_CTRL, &c); }
// bytes per microframe of the streaming interface's active alternate setting
static int reserved(Cam *c, int *alt) {
  char base[256], real[4096], p[4400]; snprintf(base, sizeof base, "/sys/class/video4linux/%s/device", c->node);
  if (!realpath(base, real)) return -1;
  char *dot = strrchr(real, '.'); if (!dot) return -1; *dot = 0;   // .../2-1.4:1.0 -> .../2-1.4:1
  snprintf(p, sizeof p, "%s.1/bAlternateSetting", real); FILE *f = fopen(p, "r"); *alt = -1; if (f) { if (fscanf(f, "%d", alt) != 1) *alt = -1; fclose(f); }
  // sysfs wMaxPacketSize drops the "x N per microframe" bits on newer kernels -> take it from the raw descriptors
  *strrchr(real, '/') = 0; snprintf(p, sizeof p, "%s/descriptors", real); int fd = open(p, O_RDONLY); if (fd < 0) { perror(p); return -1; }
  static unsigned char d[65536]; size_t n = 0; ssize_t g; while (n < sizeof d && (g = read(fd, d + n, sizeof d - n)) > 0) n += g;
  close(fd); int in = 0;
  for (size_t i = 0; i + 1 < n && d[i]; i += d[i]) {
    if (d[i + 1] == 4) in = d[i + 2] == 1 && d[i + 3] == *alt;                     // interface 1 (video), this alt setting
    if (d[i + 1] == 5 && in) { int m = d[i + 4] | d[i + 5] << 8; return (m & 0x7ff) * (1 + (m >> 11 & 3)); } }
  if (*alt) printf("  (%zu descriptor bytes, alt %d not found)\n", n, *alt);
  return *alt == 0 ? 0 : -1; }
static int start(Cam *c, int fps) {
  c->n = c->bad = 0; c->bytes = 0; c->first = c->last = c->gap = 0;
  struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE}; f.fmt.pix.width = 1280; f.fmt.pix.height = 800; f.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
  if (xio(c->fd, VIDIOC_S_FMT, &f)) { printf("  %s S_FMT: %s\n", c->node, strerror(errno)); return 0; }
  struct v4l2_streamparm sp = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE}; sp.parm.capture.timeperframe = (struct v4l2_fract){1, fps}; xio(c->fd, VIDIOC_S_PARM, &sp);
  struct v4l2_requestbuffers r = {.count = NB, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
  if (xio(c->fd, VIDIOC_REQBUFS, &r)) { printf("  %s REQBUFS: %s\n", c->node, strerror(errno)); return 0; }
  for (int i = 0; i < NB; i++) { c->buf[i] = 0; if (i >= (int)r.count) continue;
    struct v4l2_buffer b = {.index = i, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP}; xio(c->fd, VIDIOC_QUERYBUF, &b);
    c->len[i] = b.length; c->buf[i] = mmap(0, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, c->fd, b.m.offset); xio(c->fd, VIDIOC_QBUF, &b); }
  int t = V4L2_BUF_TYPE_VIDEO_CAPTURE, e = xio(c->fd, VIDIOC_STREAMON, &t), er = errno, alt, res = reserved(c, &alt);
  printf("  %s asked %d, camera set %u/%u fps: %s, reserves %d bytes (alt %d)\n", c->node, fps, sp.parm.capture.timeperframe.denominator,
         sp.parm.capture.timeperframe.numerator, e ? strerror(er) : "started", res, alt);
  c->on = !e; if (c->on) { setc_(c->fd, V4L2_CID_EXPOSURE_AUTO, 1); setc_(c->fd, V4L2_CID_EXPOSURE_ABSOLUTE, 9); }
  return c->on; }
static void stop(Cam *c) { int t = V4L2_BUF_TYPE_VIDEO_CAPTURE; xio(c->fd, VIDIOC_STREAMOFF, &t);
  for (int i = 0; i < NB; i++) if (c->buf[i] && c->buf[i] != MAP_FAILED) munmap(c->buf[i], c->len[i]);
  struct v4l2_requestbuffers r = {.count = 0, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP}; xio(c->fd, VIDIOC_REQBUFS, &r); c->on = 0; }
int main(int ac, char **av) {
  setvbuf(stdout, 0, _IOLBF, 0); double sec = ac > 1 ? atof(av[1]) : 3; int def[] = {120, 60, 30};
  for (int i = 0; i < 64 && nc < MAXC; i++) { Cam *c = &cam[nc]; char p[32]; snprintf(c->node, sizeof c->node, "video%d", i); snprintf(p, sizeof p, "/dev/%s", c->node);
    char l[4096], b[96]; snprintf(b, sizeof b, "/sys/class/video4linux/%s/device/driver", c->node); if (!realpath(b, l) || !strstr(l, "uvcvideo")) continue;
    if ((c->fd = open(p, O_RDWR | O_NONBLOCK)) < 0) { perror(p); continue; }
    struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE}; if (xio(c->fd, VIDIOC_G_FMT, &f)) { close(c->fd); continue; }      // metadata node
    c->ae0 = getc_(c->fd, V4L2_CID_EXPOSURE_AUTO); c->ex0 = getc_(c->fd, V4L2_CID_EXPOSURE_ABSOLUTE); nc++; }
  printf("USB cameras: %d\n", nc); if (!nc) return 1;
  int steps = ac > 2 ? ac - 2 : 3;
  for (int s = 0; s < steps; s++) { int fps = ac > 2 ? atoi(av[s + 2]) : def[s], ok = 0; printf("== %d fps\n", fps);
    for (int i = 0; i < nc; i++) ok += start(&cam[i], fps);
    double t0 = now();
    while (ok && now() - t0 < sec + 1) { struct pollfd p[MAXC]; for (int i = 0; i < nc; i++) p[i] = (struct pollfd){cam[i].on ? cam[i].fd : -1, POLLIN, 0};
      if (poll(p, nc, 200) <= 0) continue;
      for (int i = 0; i < nc; i++) { Cam *c = &cam[i]; if (!c->on || !p[i].revents) continue;
        struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
        if (xio(c->fd, VIDIOC_DQBUF, &b)) { if (errno != EAGAIN) { printf("  %s LOST: %s\n", c->node, strerror(errno)); c->on = 0; } continue; }
        double t = now(); if (t - t0 > 1) { if (!c->n) c->first = t; else if (t - c->last > c->gap) c->gap = t - c->last; c->last = t; c->n++; c->bytes += b.bytesused;
          unsigned char *d = c->buf[b.index]; if ((b.flags & V4L2_BUF_FLAG_ERROR) || b.bytesused < 100 || d[0] != 0xFF || d[1] != 0xD8) c->bad++; }
        xio(c->fd, VIDIOC_QBUF, &b); } }
    for (int i = 0; i < nc; i++) { Cam *c = &cam[i]; printf("  %s: %.1f fps, %.1f KB/frame, worst gap %.0f ms, bad %d\n", c->node, c->n > 1 ? (c->n - 1) / (c->last - c->first) : 0.0,
        c->n ? c->bytes / 1e3 / c->n : 0.0, c->gap * 1e3, c->bad); }
    for (int i = 0; i < nc; i++) stop(&cam[i]); usleep(300000); }
  for (int i = 0; i < nc; i++) { if (cam[i].ex0 >= 0) setc_(cam[i].fd, V4L2_CID_EXPOSURE_ABSOLUTE, cam[i].ex0); if (cam[i].ae0 >= 0) setc_(cam[i].fd, V4L2_CID_EXPOSURE_AUTO, cam[i].ae0); close(cam[i].fd); }
  return 0; }
