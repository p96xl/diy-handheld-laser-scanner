// Image step speed on real recorded frames: decode / dots / laser, per camera image.   imgbench RAW_DIR CALIB.txt [pairs]
#include <dirent.h>
#include <string>
#include "img.hpp"
using namespace std;
static vector<uint8_t> slurp(const string &p) { vector<uint8_t> b; FILE *f = fopen(p.c_str(), "rb"); if (!f) return b; fseek(f, 0, SEEK_END); b.resize(ftell(f)); fseek(f, 0, SEEK_SET); if (fread(b.data(), 1, b.size(), f) != b.size()) b.clear(); fclose(f); return b; }
static double pct(vector<double> v, double p) { if (v.empty()) return 0; sort(v.begin(), v.end()); return v[min(v.size() - 1, size_t(p * v.size()))]; }
int main(int ac, char **av) {
  if (ac < 3) return 2; string d = av[1]; int lim = ac > 3 ? atoi(av[3]) : 600; trk::Calib cal; if (!cal.load(av[2])) return 1;
  vector<string> fn; if (DIR *h = opendir((d + "/A").c_str())) { while (auto e = readdir(h)) if (strstr(e->d_name, ".jpg")) fn.push_back(e->d_name); closedir(h); } sort(fn.begin(), fn.end()); if ((int)fn.size() > lim) fn.resize(lim);
  vector<vector<uint8_t>> J; size_t bytes = 0; for (auto &f : fn) { J.push_back(slurp(d + "/A/" + f)); bytes += J.back().size(); }
  img::Image im; im.calibrate(cal, 0); vector<double> td, tdots, tl, tall; int nd = 0, nl = 0; long dots = 0, peaks = 0;
  for (auto &j : J) { double t0 = trk::now_ms(); if (!im.decode(j.data(), j.size())) continue; double t1 = trk::now_ms(); im.find_dots(); double t2 = trk::now_ms(); td.push_back(t1 - t0); tdots.push_back(t2 - t1); dots += im.dots.size();
    if (im.dots.size() < 2) { double t3 = trk::now_ms(); im.find_laser(); tl.push_back(trk::now_ms() - t3); peaks += im.peaks.size(); nl++; } else nd++; tall.push_back(trk::now_ms() - t0); }
  printf("%zu images (camera A), %.1f KB each: decode %.2f ms median (p95 %.2f), dots %.2f (p95 %.2f), laser %.2f (p95 %.2f) on %d laser images; total per image %.2f median\n", J.size(), bytes / 1024. / J.size(), pct(td, .5), pct(td, .95), pct(tdots, .5), pct(tdots, .95), pct(tl, .5), pct(tl, .95), nl, pct(tall, .5));
  printf("dot images %d (%.1f dots each), laser images %d (%.0f peaks each)\n", nd, nd ? double(dots) / J.size() : 0, nl, nl ? double(peaks) / nl : 0); }
