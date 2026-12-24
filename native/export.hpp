// Exporting a scan: a plain ZIP writer (stored, no compression: the camera images are JPEGs already) and a quick mesh
// from the point cloud (BETA). No dependencies.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <unordered_map>
#ifndef SCANNER_KEYHASH
#define SCANNER_KEYHASH
// packed-coordinate keys: mix the bits (an identity hash with power-of-two buckets would use only x)
struct KeyHash { size_t operator()(uint64_t k) const { k ^= k >> 33; k *= 0xff51afd7ed558ccdULL; k ^= k >> 33; k *= 0xc4ceb9fe1a85ec53ULL; k ^= k >> 33; return (size_t)k; } };
#endif
#include <vector>

namespace xport {
using std::string; using std::vector;

inline uint32_t crc32(const void *p, size_t n, uint32_t c = 0) {
  static const auto T = [] { std::array<uint32_t, 256> t{}; for (uint32_t i = 0; i < 256; i++) { uint32_t c = i; for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1; t[i] = c; } return t; }();
  c = ~c; const uint8_t *b = (const uint8_t *)p; for (size_t i = 0; i < n; i++) c = T[(c ^ b[i]) & 0xFF] ^ (c >> 8); return ~c; }

// ZIP, "stored" entries. Stays within the classic 4 GB format (a 10-minute scan's images are ~2 GB).
class Zip {
 public:
  string error;
  bool open(const string &path) { f = fopen(path.c_str(), "wb"); if (!f) error = "can't write " + path; return f; }
  bool add(const string &name, const string &data) { return add(name, data.data(), data.size()); }
  bool add(const string &name, const void *d, size_t n) {
    if (!f || !error.empty()) return false; if (off + n + name.size() + 30 > 0xFFFFFFF0ull) { error = "export larger than 4 GB: leave out the images, or copy the scan folder instead"; return false; }
    uint32_t c = crc32(d, n); Ent e{name, c, (uint32_t)n, (uint32_t)off}; uint8_t h[30]; hdr(h, 0x04034b50, c, (uint32_t)n, name.size());
    if (fwrite(h, 1, 30, f) != 30 || fwrite(name.data(), 1, name.size(), f) != name.size() || (n && fwrite(d, 1, n, f) != n)) { error = "write failed (storage full?)"; return false; }
    off += 30 + name.size() + n; ents.push_back(e); return true; }
  bool close() {
    if (!f) return false; uint64_t cd = off; bool ok = error.empty();
    for (auto &e : ents) { uint8_t h[46] = {}; put(h, 0x02014b50, 4); put(h + 4, 20, 2); put(h + 6, 20, 2); put(h + 16, e.crc, 4); put(h + 20, e.size, 4); put(h + 24, e.size, 4); put(h + 28, e.name.size(), 2); put(h + 42, e.off, 4);
      ok &= fwrite(h, 1, 46, f) == 46 && fwrite(e.name.data(), 1, e.name.size(), f) == e.name.size(); off += 46 + e.name.size(); }
    uint8_t z[22] = {}; put(z, 0x06054b50, 4); put(z + 8, ents.size(), 2); put(z + 10, ents.size(), 2); put(z + 12, off - cd, 4); put(z + 16, cd, 4); ok &= fwrite(z, 1, 22, f) == 22;
    ok &= !fclose(f); f = nullptr; if (!ok && error.empty()) error = "write failed (storage full?)"; return ok; }
  ~Zip() { if (f) fclose(f); }
 private:
  struct Ent { string name; uint32_t crc, size, off; }; vector<Ent> ents; FILE *f = nullptr; uint64_t off = 0;
  static void put(uint8_t *p, uint64_t v, int n) { for (int i = 0; i < n; i++) p[i] = (v >> (8 * i)) & 0xFF; }
  static void hdr(uint8_t *h, uint32_t sig, uint32_t crc, uint32_t n, size_t nl) { std::fill(h, h + 30, 0); put(h, sig, 4); put(h + 4, 20, 2); put(h + 14, crc, 4); put(h + 18, n, 4); put(h + 22, n, 4); put(h + 26, nl, 2); } };

// ---- mesh from the cloud (BETA): occupancy on a sparse voxel grid, smoothed, then "surface nets" (a vertex per surface
// cell, a quad per crossed grid edge). It wraps the cloud in a thin closed skin about 2-3 voxels thick: good for looking
// at, measuring and printing a rough copy, not a replacement for proper surface reconstruction.
struct Mesh { vector<float> v; vector<uint32_t> f; double voxel = 0; };
inline Mesh mesh(const float *xyz, size_t n, double voxel, const std::function<void(double)> &progress = {}) {
  Mesh m; m.voxel = voxel; if (n < 100) return m; const int64_t B = 1 << 20;
  auto key = [&](int64_t x, int64_t y, int64_t z) { return (uint64_t)(x + B) | (uint64_t)(y + B) << 21 | (uint64_t)(z + B) << 42; };
  auto unkey = [&](uint64_t k, int64_t &x, int64_t &y, int64_t &z) { x = (int64_t)(k & 0x1FFFFF) - B; y = (int64_t)((k >> 21) & 0x1FFFFF) - B; z = (int64_t)((k >> 42) & 0x1FFFFF) - B; };
  std::unordered_map<uint64_t, uint32_t, KeyHash> cnt; cnt.reserve(n / 2);
  for (size_t i = 0; i < n; i++) { int64_t x = std::floor(xyz[3 * i] / voxel), y = std::floor(xyz[3 * i + 1] / voxel), z = std::floor(xyz[3 * i + 2] / voxel); if (std::llabs(x) >= B || std::llabs(y) >= B || std::llabs(z) >= B) continue; cnt[key(x, y, z)]++; }
  if (progress) progress(.2);
  std::unordered_map<uint64_t, uint8_t, KeyHash> fld; fld.reserve(cnt.size() * 8);                // field = occupied voxels (>= 2 points: lone strays don't count) in the 3x3x3 block around each grid point
  for (auto &c : cnt) { if (c.second < 2) continue; int64_t x, y, z; unkey(c.first, x, y, z); for (int dz = -1; dz <= 1; dz++) for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) fld[key(x + dx, y + dy, z + dz)]++; }
  cnt.clear(); if (progress) progress(.45);
  const float iso = 3.5f; auto F = [&](int64_t x, int64_t y, int64_t z) -> float { auto it = fld.find(key(x, y, z)); return it == fld.end() ? 0.f : it->second; };
  std::unordered_map<uint64_t, uint32_t, KeyHash> vid; vid.reserve(fld.size() / 2);              // cell (min corner) -> vertex
  static const int E[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
  for (auto &p : fld) { int64_t X, Y, Z; unkey(p.first, X, Y, Z);
    for (int c = 0; c < 8; c++) { int64_t x = X - (c & 1), y = Y - ((c >> 1) & 1), z = Z - ((c >> 2) & 1); uint64_t k = key(x, y, z); if (vid.count(k)) continue;   // every cell touching a field point
      float v[8]; int in = 0; for (int i = 0; i < 8; i++) { v[i] = F(x + (i & 1), y + ((i >> 1) & 1), z + ((i >> 2) & 1)); in += v[i] >= iso; } if (in == 0 || in == 8) continue;
      double s[3] = {0, 0, 0}; int ne = 0; for (auto &e : E) { float a = v[e[0]], b = v[e[1]]; if ((a >= iso) == (b >= iso)) continue; double t = (iso - a) / (b - a); for (int d = 0; d < 3; d++) { int pa = (e[0] >> d) & 1, pb = (e[1] >> d) & 1; s[d] += pa + t * (pb - pa); } ne++; }
      vid[k] = m.v.size() / 3; for (int d = 0; d < 3; d++) m.v.push_back((float)(((d == 0 ? x : d == 1 ? y : z) + s[d] / ne + .5) * voxel)); } }
  if (progress) progress(.75);
  for (auto &p : fld) { int64_t x, y, z; unkey(p.first, x, y, z); float a = p.second;          // grid edges from this point along +x, +y, +z that cross the surface -> one quad
    for (int ax = 0; ax < 3; ax++) { float b = F(x + (ax == 0), y + (ax == 1), z + (ax == 2)); if ((a >= iso) == (b >= iso)) continue;
      int u = (ax + 1) % 3, w = (ax + 2) % 3; uint32_t q[4]; bool ok = true;
      for (int i = 0; i < 4; i++) { int64_t c[3] = {x, y, z}; c[u] -= (i == 1 || i == 2); c[w] -= (i >= 2); auto it = vid.find(key(c[0], c[1], c[2])); if (it == vid.end()) { ok = false; break; } q[i] = it->second; }
      if (!ok) continue; if (a >= iso) std::swap(q[1], q[3]);                                   // outward-facing
      m.f.insert(m.f.end(), {q[0], q[1], q[2], q[0], q[2], q[3]}); } }
  // drop small floating pieces (stray laser hits become little blobs): keep pieces with at least 1% of the biggest one's triangles
  { size_t nv = m.v.size() / 3; vector<uint32_t> par(nv); for (size_t i = 0; i < nv; i++) par[i] = i; auto root = [&](uint32_t i) { while (par[i] != i) i = par[i] = par[par[i]]; return i; };
    for (size_t i = 0; i < m.f.size(); i += 3) { uint32_t a = root(m.f[i]), b = root(m.f[i + 1]), c = root(m.f[i + 2]); par[b] = a; par[root(c)] = a; }
    vector<uint32_t> sz(nv, 0); for (size_t i = 0; i < m.f.size(); i += 3) sz[root(m.f[i])]++; uint32_t big = *std::max_element(sz.begin(), sz.end());
    vector<uint32_t> keep; keep.reserve(m.f.size()); for (size_t i = 0; i < m.f.size(); i += 3) if (sz[root(m.f[i])] * 100 >= big) keep.insert(keep.end(), {m.f[i], m.f[i + 1], m.f[i + 2]});
    vector<int64_t> map(nv, -1); vector<float> v2; for (auto &i : keep) { if (map[i] < 0) { map[i] = v2.size() / 3; v2.insert(v2.end(), {m.v[3 * i], m.v[3 * i + 1], m.v[3 * i + 2]}); } i = map[i]; } m.v.swap(v2); m.f.swap(keep); }
  if (progress) progress(1); return m; }

// ---- mesh with what the scanner knew: TSDF fusion. Every laser point says "surface here, and empty space between here and
// the camera"; a signed distance is averaged per voxel over all rays near it (noise averages out along the line of
// sight), and the surface is where it crosses zero, seen by enough rays. One clean sheet instead of a blob.
// Frames: pose R (row-major) + t of the scanner (camera A at its origin), points in scanner coordinates.
struct Frame { float R[9], t[3]; vector<float> p; };
inline vector<Frame> read_frames(const string &path) {                // the scanner's cloud_frames.bin
  vector<Frame> fr; FILE *f = fopen(path.c_str(), "rb"); if (!f) return fr; char m[4]; uint32_t n = 0;
  if (fread(m, 1, 4, f) == 4 && !memcmp(m, "SFR1", 4) && fread(&n, 4, 1, f) == 1) for (uint32_t i = 0; i < n; i++) { Frame x; uint32_t k; if (fread(x.R, 4, 9, f) != 9 || fread(x.t, 4, 3, f) != 3 || fread(&k, 4, 1, f) != 1) break; x.p.resize(3 * (size_t)k); if (k && fread(x.p.data(), 4, 3 * (size_t)k, f) != 3 * (size_t)k) break; fr.push_back(std::move(x)); }
  fclose(f); return fr; }
// Surface from oriented points: points are first averaged into small cells (keeping which way the camera saw them from),
// each gets a normal from its neighbours (flipped to face the camera: the scanner knows this, generic tools have to
// guess), and the signed distance to the nearby tangent planes is blended per voxel (Gaussian weights). Gaps between
// laser lines fill in, a doubled layer from drift averages into one, and where there's no data the surface simply ends.
inline Mesh tsdf(const vector<Frame> &frames, double v, const std::function<void(double)> &progress = {}) {
  Mesh m; m.voxel = v; const int64_t O = 1 << 20;
  auto key = [&](int64_t x, int64_t y, int64_t z) { return (uint64_t)(x + O) | (uint64_t)(y + O) << 21 | (uint64_t)(z + O) << 42; };
  auto unkey = [&](uint64_t k, int64_t &x, int64_t &y, int64_t &z) { x = (int64_t)(k & 0x1FFFFF) - O; y = (int64_t)((k >> 21) & 0x1FFFFF) - O; z = (int64_t)((k >> 42) & 0x1FFFFF) - O; };
  // 1. points into cells of v: mean position, mean direction to the camera, count
  struct P { double x = 0, y = 0, z = 0, cx = 0, cy = 0, cz = 0; int n = 0; float nx = 0, ny = 0, nz = 0; bool ok = false; };
  std::unordered_map<uint64_t, P, KeyHash> cell; cell.reserve(1 << 18);
  for (auto &f : frames) for (size_t i = 0; i + 2 < f.p.size(); i += 3) {
    double x = f.R[0] * f.p[i] + f.R[1] * f.p[i + 1] + f.R[2] * f.p[i + 2] + f.t[0], y = f.R[3] * f.p[i] + f.R[4] * f.p[i + 1] + f.R[5] * f.p[i + 2] + f.t[1], z = f.R[6] * f.p[i] + f.R[7] * f.p[i + 1] + f.R[8] * f.p[i + 2] + f.t[2];
    double dx = f.t[0] - x, dy = f.t[1] - y, dz = f.t[2] - z, L = std::sqrt(dx * dx + dy * dy + dz * dz); if (L < 1) continue;
    P &c = cell[key(std::floor(x / v), std::floor(y / v), std::floor(z / v))]; c.x += x; c.y += y; c.z += z; c.cx += dx / L; c.cy += dy / L; c.cz += dz / L; c.n++; }
  vector<P> pt; pt.reserve(cell.size()); for (auto &kv : cell) { P c = kv.second; c.x /= c.n; c.y /= c.n; c.z /= c.n; pt.push_back(c); } cell.clear();
  if (progress) progress(.15);
  // 2. normals: plane through the neighbours within RN (grid of RN cells), smallest-spread direction, facing the camera
  const double RN = std::max(2.0, 3 * v); std::unordered_map<uint64_t, vector<uint32_t>, KeyHash> grid; grid.reserve(pt.size());
  for (uint32_t i = 0; i < pt.size(); i++) grid[key(std::floor(pt[i].x / RN), std::floor(pt[i].y / RN), std::floor(pt[i].z / RN))].push_back(i);
  for (auto &p : pt) { int64_t gx = std::floor(p.x / RN), gy = std::floor(p.y / RN), gz = std::floor(p.z / RN); double mx = 0, my = 0, mz = 0, W = 0, C[6] = {0, 0, 0, 0, 0, 0}; vector<uint32_t> nb;
    for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) for (int c = -1; c <= 1; c++) { auto it = grid.find(key(gx + a, gy + b, gz + c)); if (it == grid.end()) continue; for (auto j : it->second) { double ex = pt[j].x - p.x, ey = pt[j].y - p.y, ez = pt[j].z - p.z; if (ex * ex + ey * ey + ez * ez < RN * RN) nb.push_back(j); } }
    if (nb.size() < 6) continue; for (auto j : nb) { mx += pt[j].x; my += pt[j].y; mz += pt[j].z; } W = nb.size(); mx /= W; my /= W; mz /= W;
    for (auto j : nb) { double ex = pt[j].x - mx, ey = pt[j].y - my, ez = pt[j].z - mz; C[0] += ex * ex; C[1] += ex * ey; C[2] += ex * ez; C[3] += ey * ey; C[4] += ey * ez; C[5] += ez * ez; }
    double A[3][3] = {{C[0], C[1], C[2]}, {C[1], C[3], C[4]}, {C[2], C[4], C[5]}}, V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int sweep = 0; sweep < 12; sweep++) for (int pp = 0; pp < 2; pp++) for (int q = pp + 1; q < 3; q++) {                 // Jacobi eigen-solve, 3x3
      if (std::fabs(A[pp][q]) < 1e-12) continue; double th = (A[q][q] - A[pp][pp]) / (2 * A[pp][q]), t = (th >= 0 ? 1 : -1) / (std::fabs(th) + std::sqrt(th * th + 1)), c = 1 / std::sqrt(t * t + 1), sn = t * c;
      for (int k = 0; k < 3; k++) { double a = A[k][pp], b = A[k][q]; A[k][pp] = c * a - sn * b; A[k][q] = sn * a + c * b; } for (int k = 0; k < 3; k++) { double a = A[pp][k], b = A[q][k]; A[pp][k] = c * a - sn * b; A[q][k] = sn * a + c * b; }
      for (int k = 0; k < 3; k++) { double a = V[k][pp], b = V[k][q]; V[k][pp] = c * a - sn * b; V[k][q] = sn * a + c * b; } }
    int e = 0; for (int k = 1; k < 3; k++) if (A[k][k] < A[e][e]) e = k; double nx = V[0][e], ny = V[1][e], nz = V[2][e];
    if (nx * p.cx + ny * p.cy + nz * p.cz < 0) { nx = -nx; ny = -ny; nz = -nz; } p.nx = nx; p.ny = ny; p.nz = nz; p.ok = true; }
  grid.clear(); if (progress) progress(.45);
  // 3. signed distance per voxel: Gaussian blend of distances to the nearby tangent planes
  struct D { float wd = 0, w = 0; }; std::unordered_map<uint64_t, D, KeyHash> fld; fld.reserve(pt.size() * 40);
  const double R = 2.5 * v + .75, sg = R / 2; const int r = (int)std::ceil(R / v);
  for (auto &p : pt) { if (!p.ok) continue; int64_t X = std::llround(p.x / v), Y = std::llround(p.y / v), Z = std::llround(p.z / v); double wp = std::min(p.n, 8);
    for (int a = -r; a <= r; a++) for (int b = -r; b <= r; b++) for (int c = -r; c <= r; c++) { double ex = (X + a) * v - p.x, ey = (Y + b) * v - p.y, ez = (Z + c) * v - p.z, d2 = ex * ex + ey * ey + ez * ez; if (d2 > R * R) continue;
      double w = wp * std::exp(-d2 / (2 * sg * sg)); D &q = fld[key(X + a, Y + b, Z + c)]; q.wd += (float)(w * (ex * p.nx + ey * p.ny + ez * p.nz)); q.w += (float)w; } }
  if (progress) progress(.7);
  const float WMIN = 4; auto F = [&](int64_t x, int64_t y, int64_t z, float &d) { auto it = fld.find(key(x, y, z)); if (it == fld.end() || it->second.w < WMIN) return false; d = it->second.wd / it->second.w; return true; };
  // 4. surface nets: a vertex per cell with a sign change, a quad per crossed edge
  std::unordered_map<uint64_t, uint32_t, KeyHash> vid; vid.reserve(fld.size() / 4);
  static const int E[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
  for (auto &kv : fld) { int64_t x, y, z; unkey(kv.first, x, y, z); float c8[8]; bool ok = true; int neg = 0;
    for (int k = 0; k < 8 && ok; k++) { ok = F(x + (k & 1), y + ((k >> 1) & 1), z + ((k >> 2) & 1), c8[k]); neg += c8[k] < 0; } if (!ok || neg == 0 || neg == 8) continue;
    double s3[3] = {0, 0, 0}; int ne = 0; for (auto &e : E) { float a = c8[e[0]], b = c8[e[1]]; if ((a < 0) == (b < 0)) continue; double t = a / (a - b); for (int dd = 0; dd < 3; dd++) { int pa = (e[0] >> dd) & 1, pb = (e[1] >> dd) & 1; s3[dd] += pa + t * (pb - pa); } ne++; }
    vid[kv.first] = m.v.size() / 3; m.v.insert(m.v.end(), {(float)((x + s3[0] / ne) * v), (float)((y + s3[1] / ne) * v), (float)((z + s3[2] / ne) * v)}); }
  if (progress) progress(.85);
  for (auto &kv : vid) { int64_t x, y, z; unkey(kv.first, x, y, z);
    for (int ax = 0; ax < 3; ax++) {                                                                  // each crossed grid edge once: from the one of its 4 cells lowest in the other two axes
      int u = (ax + 1) % 3, w = (ax + 2) % 3; int64_t g[3] = {x, y, z}; g[u]++; g[w]++; float a, b; int64_t g2[3] = {g[0], g[1], g[2]}; g2[ax]++;
      if (!F(g[0], g[1], g[2], a) || !F(g2[0], g2[1], g2[2], b) || (a < 0) == (b < 0)) continue; uint32_t q[4]; bool ok = true;
      for (int i = 0; i < 4 && ok; i++) { int64_t c[3] = {g[0], g[1], g[2]}; c[u] -= (i == 1 || i == 2); c[w] -= (i >= 2); auto it = vid.find(key(c[0], c[1], c[2])); if (it == vid.end()) ok = false; else q[i] = it->second; }
      if (!ok) continue; if (a > 0) std::swap(q[1], q[3]); m.f.insert(m.f.end(), {q[0], q[1], q[2], q[0], q[2], q[3]}); } }
  // a little smoothing (Taubin: shrink-free) and the small floating pieces out
  { size_t nv = m.v.size() / 3; vector<vector<uint32_t>> nb(nv); for (size_t i = 0; i < m.f.size(); i += 3) for (int a = 0; a < 3; a++) { nb[m.f[i + a]].push_back(m.f[i + (a + 1) % 3]); }
    for (int it = 0; it < 6; it++) { double lam = it % 2 ? -.53 : .5; vector<float> nvx = m.v; for (size_t i = 0; i < nv; i++) { if (nb[i].empty()) continue; double c[3] = {0, 0, 0}; for (auto j : nb[i]) for (int d = 0; d < 3; d++) c[d] += m.v[3 * j + d]; for (int d = 0; d < 3; d++) nvx[3 * i + d] = (float)(m.v[3 * i + d] + lam * (c[d] / nb[i].size() - m.v[3 * i + d])); } m.v.swap(nvx); } }
  Mesh clean = m; { size_t nv = m.v.size() / 3; if (nv) { vector<uint32_t> par(nv); for (size_t i = 0; i < nv; i++) par[i] = i; auto root = [&](uint32_t i) { while (par[i] != i) i = par[i] = par[par[i]]; return i; };
      for (size_t i = 0; i < m.f.size(); i += 3) { uint32_t a = root(m.f[i]), b = root(m.f[i + 1]); par[b] = a; par[root(m.f[i + 2])] = a; } vector<uint32_t> sz(nv, 0); for (size_t i = 0; i < m.f.size(); i += 3) sz[root(m.f[i])]++; uint32_t big = *std::max_element(sz.begin(), sz.end());
      (void)big; const uint32_t min_piece = 60;    // only truly tiny scraps (~17 mm2) go: a relative cut would drop real isolated details on big scans
      vector<int64_t> map(nv, -1); clean.v.clear(); clean.f.clear(); for (size_t i = 0; i < m.f.size(); i += 3) { if (sz[root(m.f[i])] < min_piece) continue; for (int a = 0; a < 3; a++) { uint32_t j = m.f[i + a]; if (map[j] < 0) { map[j] = clean.v.size() / 3; clean.v.insert(clean.v.end(), {m.v[3 * j], m.v[3 * j + 1], m.v[3 * j + 2]}); } clean.f.push_back(map[j]); } } } }
  if (progress) progress(1); return clean; }

inline string mesh_ply(const Mesh &m) {
  char h[256]; int k = snprintf(h, sizeof h, "ply\nformat binary_little_endian 1.0\ncomment voxel %.2f mm (beta mesh)\nelement vertex %zu\nproperty float x\nproperty float y\nproperty float z\nelement face %zu\nproperty list uchar uint vertex_indices\nend_header\n", m.voxel, m.v.size() / 3, m.f.size() / 3);
  string o(h, k); o.append((const char *)m.v.data(), m.v.size() * 4); for (size_t i = 0; i < m.f.size(); i += 3) { o.push_back(3); o.append((const char *)&m.f[i], 12); } return o; }
}  // namespace xport
