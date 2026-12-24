// Stereo calibration inside the scanner (no PC needed): a ChArUco board, printed or on any screen, seen by both cameras.
// Same board, steps and output as tools/stereocal.py: per-camera calibration (bad views dropped), stereo with fixed
// intrinsics (bad pairs dropped), joint refinement, rectification, and the 101 numbers of calib.txt (features.write_calib).
#pragma once
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>
#include <mutex>
#include <string>
#include <vector>

namespace calib {
using std::string; using std::vector;
constexpr int SQX = 9, SQY = 6, W = 1280, H = 800, GX = 8, GY = 5; constexpr double MARKER = .7;
constexpr int MIN_CORNERS = 12, MIN_COMMON = 10, MAX_VIEWS = 50, MIN_VIEWS = 15;

struct Det { vector<cv::Point2f> c; vector<int> id; };

class Calibrator {
 public:
  // square_mm: one square's side. The page asks for the width of the whole board (9 squares) and divides.
  void begin(double square_mm) {
    std::lock_guard<std::mutex> l(m); sq = square_mm; views.clear(); for (auto &c : cover) c.assign(GX * GY, 0); last[0] = last[1] = {}; prev = {}; report.clear(); msg = "Hold the board in view of both cameras"; ok_file = false;
    board = cv::makePtr<cv::aruco::CharucoBoard>(cv::Size(SQX, SQY), (float)sq, (float)(sq * MARKER), cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));
    det = cv::makePtr<cv::aruco::CharucoDetector>(*board); active = true; }
  bool on() const { return active; }
  void stop() { std::lock_guard<std::mutex> l(m); active = false; }

  // one synced pair (gray, 1280x800): detect, then capture by itself when the board is still, seen well by both, and new
  void frame(const uint8_t *ga, const uint8_t *gb) {
    if (!active) return; Det d[2]; const uint8_t *g[2] = {ga, gb};
    for (int c = 0; c < 2; c++) { cv::Mat im(H, W, CV_8U, (void *)g[c]), cc, ci; det->detectBoard(im, cc, ci); if (!cc.empty()) { d[c].c.assign((cv::Point2f *)cc.data, (cv::Point2f *)cc.data + cc.total()); d[c].id.assign((int *)ci.data, (int *)ci.data + ci.total()); } }
    std::lock_guard<std::mutex> l(m); last[0] = d[0]; last[1] = d[1];
    int common = 0; for (int i : d[0].id) common += std::count(d[1].id.begin(), d[1].id.end(), i);
    double move = still(d[0]); prev = d[0];
    if ((int)d[0].id.size() < MIN_CORNERS || (int)d[1].id.size() < MIN_CORNERS || common < MIN_COMMON) { msg = d[0].id.empty() && d[1].id.empty() ? "No board seen" : "Both cameras need to see more of the board"; return; }
    if ((int)views.size() >= MAX_VIEWS) { msg = "Enough views: press Calculate"; return; }
    if (move > 1.0) { msg = "Hold still..."; return; }
    if (!novel(d[0])) { msg = "Move to a new angle / position (tilt it, change distance, cover the red areas)"; return; }
    views.push_back({d[0], d[1]}); for (int c = 0; c < 2; c++) for (auto &p : d[c].c) cover[c][std::clamp((int)(p.y * GY / H), 0, GY - 1) * GX + std::clamp((int)(p.x * GX / W), 0, GX - 1)]++;
    msg = "Captured " + std::to_string(views.size()); }

  string json() {                                                     // for the page: live corners, captures, coverage
    std::lock_guard<std::mutex> l(m); string o = "{\"on\":" + string(active ? "true" : "false") + ",\"views\":" + std::to_string(views.size()) + ",\"need\":" + std::to_string(MIN_VIEWS) + ",\"msg\":\"" + esc(msg) + "\",\"cams\":[";
    for (int c = 0; c < 2; c++) { o += c ? ",{" : "{"; o += "\"pts\":["; for (size_t i = 0; i < last[c].c.size(); i++) o += (i ? "," : "") + std::to_string((int)last[c].c[i].x) + "," + std::to_string((int)last[c].c[i].y);
      o += "],\"cover\":["; for (int i = 0; i < GX * GY; i++) o += (i ? "," : "") + std::to_string(cover[c][i]); o += "]}"; }
    return o + "],\"grid\":[" + std::to_string(GX) + "," + std::to_string(GY) + "],\"report\":\"" + esc(report) + "\",\"saved\":" + (ok_file ? "true" : "false") + "}"; }

  // the whole calculation; out = the 101 numbers of calib.txt. false + report says why.
  bool solve(double *out) {
    vector<View> v; { std::lock_guard<std::mutex> l(m); v = views; report = "Calculating..."; }
    vector<string> lines; auto fin = [&](bool ok) { string r; for (auto &s : lines) r += s + "\n"; std::lock_guard<std::mutex> l(m); report = r; ok_file = ok; return ok; };
    vector<cv::Point3f> all = board->getChessboardCorners(); cv::Size size(W, H); char b[400];
    snprintf(b, sizeof b, "%zu views, square %.3f mm", v.size(), sq); lines.push_back(b);
    cv::Mat K[2], D[2]; vector<char> use(v.size(), 1);
    for (int c = 0; c < 2; c++) {
      vector<int> idx; for (size_t i = 0; i < v.size(); i++) if (use[i] && (int)(c ? v[i].b : v[i].a).id.size() >= MIN_CORNERS) idx.push_back(i);
      if (idx.size() < 6) { snprintf(b, sizeof b, "camera %c: only %zu usable views (need 6+)", "AB"[c], idx.size()); lines.push_back(b); return fin(false); }
      int flags = idx.size() < 15 ? cv::CALIB_FIX_K3 : 0; double rms = 0;
      for (int rnd = 0; rnd < 4; rnd++) {
        vector<vector<cv::Point3f>> obj; vector<vector<cv::Point2f>> img; for (int i : idx) { const Det &d = c ? v[i].b : v[i].a; vector<cv::Point3f> o; for (int k : d.id) o.push_back(all[k]); obj.push_back(o); img.push_back(d.c); }
        vector<cv::Mat> rv, tv; rms = cv::calibrateCamera(obj, img, size, K[c], D[c], rv, tv, flags);
        vector<double> e; for (size_t j = 0; j < idx.size(); j++) { vector<cv::Point2f> p; cv::projectPoints(obj[j], rv[j], tv[j], K[c], D[c], p); double s = 0; for (size_t k = 0; k < p.size(); k++) s += pow(cv::norm(p[k] - img[j][k]), 2); e.push_back(sqrt(s / p.size())); }
        vector<double> se = e; std::nth_element(se.begin(), se.begin() + se.size() / 2, se.end()); double lim = std::max(2 * se[se.size() / 2], 1.0); vector<int> keep; int bad = 0;
        for (size_t j = 0; j < idx.size(); j++) { if (e[j] > lim) bad++; else keep.push_back(idx[j]); }
        if (rnd < 3 && bad && keep.size() >= 8) { for (size_t j = 0; j < idx.size(); j++) if (e[j] > lim) use[idx[j]] = 0; idx = keep; snprintf(b, sizeof b, "camera %c: dropped %d blurry / bad views", "AB"[c], bad); lines.push_back(b); continue; }
        break; }
      double fx = K[c].at<double>(0, 0); snprintf(b, sizeof b, "camera %c: %zu views, error %.3f px, focal %.1f px, view %.1f deg wide", "AB"[c], idx.size(), rms, fx, 2 * atan(W / 2. / fx) * 180 / CV_PI); lines.push_back(b);
      if (D[c].total() > 5) D[c] = D[c].colRange(0, 5).clone(); }
    // stereo: views both cameras kept, common corners only
    vector<vector<cv::Point3f>> obj; vector<vector<cv::Point2f>> ia, ib;
    for (size_t i = 0; i < v.size(); i++) { if (!use[i]) continue; vector<cv::Point3f> o; vector<cv::Point2f> pa, pb;
      for (size_t k = 0; k < v[i].a.id.size(); k++) { auto it = std::find(v[i].b.id.begin(), v[i].b.id.end(), v[i].a.id[k]); if (it == v[i].b.id.end()) continue; o.push_back(all[v[i].a.id[k]]); pa.push_back(v[i].a.c[k]); pb.push_back(v[i].b.c[it - v[i].b.id.begin()]); }
      if ((int)o.size() >= MIN_COMMON) { obj.push_back(o); ia.push_back(pa); ib.push_back(pb); } }
    if (obj.size() < 5) { snprintf(b, sizeof b, "only %zu views where both cameras see the board (need 5+)", obj.size()); lines.push_back(b); return fin(false); }
    cv::Mat R, T, E, F; double rms = 0;
    for (int rnd = 0; rnd < 4; rnd++) {
      cv::Mat Ka = K[0].clone(), Da = D[0].clone(), Kb = K[1].clone(), Db = D[1].clone(); rms = cv::stereoCalibrate(obj, ia, ib, Ka, Da, Kb, Db, size, R, T, E, F, cv::CALIB_FIX_INTRINSIC);
      vector<double> e; for (size_t j = 0; j < obj.size(); j++) { cv::Mat r, t; cv::solvePnP(obj[j], ia[j], K[0], D[0], r, t); cv::Mat Rb; cv::Rodrigues(r, Rb); cv::Mat rb; cv::Rodrigues(R * Rb, rb); cv::Mat tb = R * t + T; vector<cv::Point2f> q; cv::projectPoints(obj[j], rb, tb, K[1], D[1], q); double s = 0; for (size_t k = 0; k < q.size(); k++) s += pow(cv::norm(q[k] - ib[j][k]), 2); e.push_back(sqrt(s / q.size())); }
      vector<double> se = e; std::nth_element(se.begin(), se.begin() + se.size() / 2, se.end()); double lim = std::max(2.5 * se[se.size() / 2], 1.5); int bad = 0; for (double x : e) bad += x > lim;
      if (rnd < 3 && bad && (int)obj.size() - bad >= 8) { vector<vector<cv::Point3f>> o2; vector<vector<cv::Point2f>> a2, b2; for (size_t j = 0; j < obj.size(); j++) if (e[j] <= lim) { o2.push_back(obj[j]); a2.push_back(ia[j]); b2.push_back(ib[j]); }
        obj.swap(o2); ia.swap(a2); ib.swap(b2); snprintf(b, sizeof b, "stereo: dropped %d pairs (board moved, or the rig flexed)", bad); lines.push_back(b); continue; }
      break; }
    { cv::Mat Ka = K[0].clone(), Da = D[0].clone(), Kb = K[1].clone(), Db = D[1].clone(), R2 = R.clone(), T2 = T.clone(), E2, F2;                // joint refinement from the fixed-intrinsic solution
      double r2 = cv::stereoCalibrate(obj, ia, ib, Ka, Da, Kb, Db, size, R2, T2, E2, F2, cv::CALIB_USE_INTRINSIC_GUESS | (obj.size() < 15 ? cv::CALIB_FIX_K3 : 0));
      if (r2 <= rms * 1.02) { K[0] = Ka; D[0] = Da.colRange(0, 5).clone(); K[1] = Kb; D[1] = Db.colRange(0, 5).clone(); R = R2; T = T2; rms = r2; lines.push_back("stereo: joint refinement used"); } }
    cv::Mat R1, R2, P1, P2, Q; cv::stereoRectify(K[0], D[0], K[1], D[1], size, R, T, R1, R2, P1, P2, Q, cv::CALIB_ZERO_DISPARITY, 0);      // as stereocal.py (alpha 0)
    double dy = 0, lsum = 0; size_t nd = 0, nl = 0;                                                   // checks: rectified row mismatch, triangulated sizes vs the true board
    for (size_t j = 0; j < obj.size(); j++) { vector<cv::Point2f> ra, rb; cv::undistortPoints(ia[j], ra, K[0], D[0], R1, P1); cv::undistortPoints(ib[j], rb, K[1], D[1], R2, P2);
      for (size_t k = 0; k < ra.size(); k++) { dy += fabs(ra[k].y - rb[k].y); nd++; }
      cv::Mat X; cv::triangulatePoints(P1, P2, ra, rb, X); X.convertTo(X, CV_64F); for (size_t k = 1; k < ra.size(); k++) { auto p = [&](size_t i) { return cv::Point3d(X.at<double>(0, i), X.at<double>(1, i), X.at<double>(2, i)) / X.at<double>(3, i); }; lsum += pow(cv::norm(p(k) - p(k - 1)) - cv::norm(cv::Point3d(obj[j][k] - obj[j][k - 1])), 2); nl++; } }
    double base = cv::norm(T);
    snprintf(b, sizeof b, "stereo: %zu pairs, error %.3f px, cameras %.1f mm apart", obj.size(), rms, base); lines.push_back(b);
    snprintf(b, sizeof b, "rows line up to %.3f px on average, board sizes measured back within %.3f mm (rms)", dy / std::max<size_t>(nd, 1), sqrt(lsum / std::max<size_t>(nl, 1))); lines.push_back(b);
    lines.push_back(rms < 0.6 ? "GOOD calibration: saved" : rms < 1.2 ? "OK calibration: saved (a stiffer frame would do better)" : "POOR calibration (error over 1.2 px): saved anyway; try again holding the board steadier");
    double f = P1.at<double>(0, 0), bb = fabs(P2.at<double>(0, 3) / P2.at<double>(0, 0)), sign = P2.at<double>(0, 3) > 0 ? -1 : 1;
    int k = 0; auto put = [&](const cv::Mat &mm, int n) { cv::Mat d; mm.convertTo(d, CV_64F); for (int i = 0; i < n; i++) out[k++] = d.at<double>(i / d.cols, i % d.cols); };
    put(K[0], 9); put(D[0].reshape(1, 1), 5); put(K[1], 9); put(D[1].reshape(1, 1), 5); put(R1, 9); put(R2, 9); put(P1, 12); put(P2, 12); put(Q, 16); put(R, 9); put(T.reshape(1, 1), 3); out[k++] = f; out[k++] = bb; out[k++] = sign;
    return fin(true); }

 private:
  struct View { Det a, b; };
  std::mutex m; bool active = false; double sq = 0; vector<View> views; vector<int> cover[2] = {vector<int>(GX * GY), vector<int>(GX * GY)}; Det last[2], prev; string msg, report; bool ok_file = false;
  cv::Ptr<cv::aruco::CharucoBoard> board; cv::Ptr<cv::aruco::CharucoDetector> det;
  static string esc(const string &s) { string o; for (char c : s) { if (c == '"' || c == '\\') o += '\\'; if (c == '\n') { o += "\\n"; continue; } o += (unsigned char)c < 32 ? ' ' : c; } return o; }
  double still(const Det &d) const { vector<double> e; for (size_t i = 0; i < d.id.size(); i++) { auto it = std::find(prev.id.begin(), prev.id.end(), d.id[i]); if (it != prev.id.end()) e.push_back(cv::norm(d.c[i] - prev.c[it - prev.id.begin()])); } if (e.size() < 6) return 99; std::nth_element(e.begin(), e.begin() + e.size() / 2, e.end()); return e[e.size() / 2]; }
  bool novel(const Det &d) const {                                    // differs from every captured view by > 40 px on average (camera A)
    for (auto &v : views) { double s = 0; int n = 0; for (size_t i = 0; i < d.id.size(); i++) { auto it = std::find(v.a.id.begin(), v.a.id.end(), d.id[i]); if (it != v.a.id.end()) { s += cv::norm(d.c[i] - v.a.c[it - v.a.id.begin()]); n++; } } if (n >= 6 && s / n < 40) return false; }
    return true; }
};
}  // namespace calib
