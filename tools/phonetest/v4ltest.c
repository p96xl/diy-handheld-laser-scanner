// USB camera check for a rooted phone (static aarch64 binary, plain V4L2): stream MJPEG 1280x800 and see whether
// exposure and FSIN trigger mode really work. Camera controls are put back at the end.
//   v4ltest /dev/videoN [seconds per step]
// Build: zig cc -target aarch64-linux-musl -static -O2 v4ltest.c -o v4ltest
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

static int fd;
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static int xio(unsigned long r, void *a) { int e; do e = ioctl(fd, r, a); while (e < 0 && errno == EINTR); return e; }
static int getc_(unsigned id, int *v) { struct v4l2_control c = {.id = id}; int e = xio(VIDIOC_G_CTRL, &c); *v = c.value; return e; }
static int setc_(const char *n, unsigned id, int v) {
  struct v4l2_control c = {.id = id, .value = v}; int g = -1;
  int e = xio(VIDIOC_S_CTRL, &c); const char *why = e ? strerror(errno) : "ok"; getc_(id, &g);
  printf("  set %s=%d: %s, reads back %d\n", n, v, why, g); return e; }
static void *buf[8];

static int run(const char *name, double skip, double sec) {   // -> frames counted
  double t0 = now(), last = 0, gap = 0, first = 0; long bytes = 0; int n = 0, err = 0;
  while (now() - t0 < skip + sec) {
    struct pollfd p = {.fd = fd, .events = POLLIN};
    if (poll(&p, 1, 200) <= 0) continue;
    if (p.revents & (POLLERR | POLLHUP)) { printf("  camera error/unplugged\n"); return -1; }
    struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
    if (xio(VIDIOC_DQBUF, &b)) { printf("  DQBUF %s\n", strerror(errno)); return -1; }
    double t = now();
    if (t - t0 > skip) { if (!n) first = t; else if (t - last > gap) gap = t - last; last = t; n++; bytes += b.bytesused;
      if (b.flags & V4L2_BUF_FLAG_ERROR) err++; }
    xio(VIDIOC_QBUF, &b);
  }
  printf("%-34s %6.1f fps, %5.1f KB/frame, worst gap %.0f ms, bad %d\n", name, n > 1 ? (n - 1) / (last - first) : 0.0,
         n ? bytes / 1000.0 / n : 0.0, gap * 1e3, err);
  fflush(stdout); return n; }

int main(int c, char **v) {
  if (c < 2) return 2;
  double sec = c > 2 ? atof(v[2]) : 3;
  if ((fd = open(v[1], O_RDWR | O_NONBLOCK)) < 0) { perror("open"); return 1; }
  struct v4l2_capability cap = {0}; xio(VIDIOC_QUERYCAP, &cap); printf("%s (%s)\n", cap.card, cap.driver);
  if (strcmp((char *)cap.driver, "uvcvideo")) { printf("not a USB camera, stopping\n"); return 1; }
  const unsigned AE = V4L2_CID_EXPOSURE_AUTO, EX = V4L2_CID_EXPOSURE_ABSOLUTE, TR = V4L2_CID_FOCUS_AUTO;
  int ae0 = 0, ex0 = 0, tr0 = 0; int ha = !getc_(AE, &ae0), he = !getc_(EX, &ex0), ht = !getc_(TR, &tr0);
  printf("controls: auto_exposure %s(%d) exposure %s(%d) trigger/focus_auto %s(%d)\n", ha ? "yes" : "NO", ae0, he ? "yes" : "NO", ex0, ht ? "yes" : "NO", tr0);
  struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
  f.fmt.pix.width = 1280; f.fmt.pix.height = 800; f.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
  if (xio(VIDIOC_S_FMT, &f)) { perror("S_FMT"); return 1; }
  struct v4l2_streamparm sp = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE}; sp.parm.capture.timeperframe = (struct v4l2_fract){1, 120};
  xio(VIDIOC_S_PARM, &sp);
  printf("format %.4s %ux%u, %u/%u fps\n", (char *)&f.fmt.pix.pixelformat, f.fmt.pix.width, f.fmt.pix.height,
         sp.parm.capture.timeperframe.denominator, sp.parm.capture.timeperframe.numerator);
  struct v4l2_requestbuffers r = {.count = 6, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
  if (xio(VIDIOC_REQBUFS, &r)) { perror("REQBUFS"); return 1; }
  for (unsigned i = 0; i < r.count && i < 8; i++) {
    struct v4l2_buffer b = {.index = i, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP}; xio(VIDIOC_QUERYBUF, &b);
    buf[i] = mmap(0, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset); xio(VIDIOC_QBUF, &b); }
  int t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xio(VIDIOC_STREAMON, &t)) { perror("STREAMON"); return 1; }
  run("as plugged in", 1, sec);
  setc_("auto_exposure", AE, 1);
  setc_("exposure", EX, 80); run("exposure 8 ms", 1, sec);
  setc_("exposure", EX, 9);  run("exposure 0.9 ms (KB should drop)", 1, sec);
  setc_("trigger", TR, 1);   run("trigger on, no Nano (want ~0 fps)", 1, sec);
  setc_("trigger", TR, 0);   run("trigger off again", 1, sec);
  if (he) setc_("exposure", EX, ex0);
  if (ha) setc_("auto_exposure", AE, ae0);
  if (ht) setc_("trigger", TR, tr0);
  xio(VIDIOC_STREAMOFF, &t); return 0; }
