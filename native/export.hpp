// Exporting a scan: a plain ZIP writer (stored, no compression: the camera images are JPEGs already) and a quick mesh
// from the point cloud (BETA). No dependencies.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <unordered_map>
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
  std::unordered_map<uint64_t, uint32_t> cnt; cnt.reserve(n / 2);
  for (size_t i = 0; i < n; i++) { int64_t x = std::floor(xyz[3 * i] / voxel), y = std::floor(xyz[3 * i + 1] / voxel), z = std::floor(xyz[3 * i + 2] / voxel); if (std::llabs(x) >= B || std::llabs(y) >= B || std::llabs(z) >= B) continue; cnt[key(x, y, z)]++; }
  if (progress) progress(.2);
  std::unordered_map<uint64_t, uint8_t> fld; fld.reserve(cnt.size() * 8);                // field = occupied voxels (>= 2 points: lone strays don't count) in the 3x3x3 block around each grid point
  for (auto &c : cnt) { if (c.second < 2) continue; int64_t x, y, z; unkey(c.first, x, y, z); for (int dz = -1; dz <= 1; dz++) for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) fld[key(x + dx, y + dy, z + dz)]++; }
  cnt.clear(); if (progress) progress(.45);
  const float iso = 3.5f; auto F = [&](int64_t x, int64_t y, int64_t z) -> float { auto it = fld.find(key(x, y, z)); return it == fld.end() ? 0.f : it->second; };
  std::unordered_map<uint64_t, uint32_t> vid; vid.reserve(fld.size() / 2);              // cell (min corner) -> vertex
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

inline string mesh_ply(const Mesh &m) {
  char h[256]; int k = snprintf(h, sizeof h, "ply\nformat binary_little_endian 1.0\ncomment voxel %.2f mm (beta mesh)\nelement vertex %zu\nproperty float x\nproperty float y\nproperty float z\nelement face %zu\nproperty list uchar uint vertex_indices\nend_header\n", m.voxel, m.v.size() / 3, m.f.size() / 3);
  string o(h, k); o.append((const char *)m.v.data(), m.v.size() * 4); for (size_t i = 0; i < m.f.size(); i += 3) { o.push_back(3); o.append((const char *)&m.f[i], 12); } return o; }
}  // namespace xport
