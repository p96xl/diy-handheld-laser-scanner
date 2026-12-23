// Windows (work in progress, not yet run on real hardware): cameras through Media Foundation, the Nano through its COM port.
// Included by rig.hpp. Needs the Windows headers first (scanner.cpp includes winsock2.h with NOMINMAX + _WIN32_WINNT).
//
// The cameras need three things Windows' camera stack doesn't do by default:
//  * MJPEG 1280x800 at 120 fps delivered undecoded: the source reader with converters disabled + the native MJPG type.
//  * Manual exposure ~0.9 ms: IAMCameraControl, which counts exposure in powers of two seconds: 2^-10 s = 0.98 ms is the
//    closest step (the lasers are only on for the first ~0.95 ms of it, the extra 0.03 ms just adds a little room light).
//  * Trigger mode, which these boards put on the UVC "focus, auto" control: the AUTO flag of CameraControl_Focus. If the
//    Windows driver doesn't offer a focus control for them, trigger mode can't be switched from here (probe reports it).
#pragma once
#include <initguid.h>          // the GUIDs below get defined here (one translation unit: scanner.cpp)
#include <cfgmgr32.h>
#include <devguid.h>
#include <devpkey.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <setupapi.h>
#include <strmif.h>

namespace rig {
inline string narrow(const wchar_t *w) { if (!w) return ""; int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr); string s(n > 0 ? n - 1 : 0, 0); if (n > 1) WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr); return s; }
inline std::wstring widen(const string &s) { int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0); std::wstring w(n > 0 ? n - 1 : 0, 0); if (n > 1) MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, w.data(), n); return w; }
inline std::wstring upper(std::wstring s) { for (auto &c : s) c = towupper(c); return s; }
template <class T> void rel(T *&p) { if (p) { p->Release(); p = nullptr; } }
inline bool mf_ready() { static const bool ok = [] { CoInitializeEx(nullptr, COINIT_MULTITHREADED); return SUCCEEDED(MFStartup(MF_VERSION, MFSTARTUP_LITE)); }(); CoInitializeEx(nullptr, COINIT_MULTITHREADED); return ok; }   // per calling thread: join the multithreaded apartment

// "Port_#0003.Hub_#0002" of the camera's USB device (both boards report the same serial number, so the port is the only way to tell them apart)
inline string usb_port(const std::wstring &link) {
  std::wstring s = link; if (!s.compare(0, 4, L"\\\\?\\")) s = s.substr(4); size_t g = s.find(L"#{"); if (g != std::wstring::npos) s = s.substr(0, g); for (auto &c : s) if (c == L'#') c = L'\\';     // symbolic link -> device instance id
  DEVINST d, p; if (CM_Locate_DevNodeW(&d, s.data(), CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS) return narrow(s.c_str());
  DEVINST cand[2] = {d, d}; if (CM_Get_Parent(&p, d, 0) == CR_SUCCESS) cand[0] = p;                 // the camera interface (MI_00) sits under the composite USB device
  for (DEVINST x : cand) { DEVPROPTYPE t; wchar_t b[256] = {}; ULONG n = sizeof b; if (CM_Get_DevNode_PropertyW(x, &DEVPKEY_Device_LocationInfo, &t, (PBYTE)b, &n, 0) == CR_SUCCESS && b[0]) return narrow(b); }
  return narrow(s.c_str()); }

// the scanner's cameras only (innomaker U20CAM: USB 0c45:636d), so a laptop's own webcam is never picked
inline vector<CamInfo> find_cams() {
  vector<CamInfo> v; if (!mf_ready()) return v; IMFAttributes *a = nullptr; if (FAILED(MFCreateAttributes(&a, 1))) return v; a->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
  IMFActivate **d = nullptr; UINT32 n = 0;
  if (SUCCEEDED(MFEnumDeviceSources(a, &d, &n))) for (UINT32 i = 0; i < n; i++) {
    wchar_t *name = nullptr, *link = nullptr; UINT32 k; d[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &name, &k); d[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &link, &k);
    if (link && upper(link).find(L"VID_0C45&PID_636D") != std::wstring::npos) v.push_back({narrow(link), usb_port(link), name ? narrow(name) : "USB camera"});
    CoTaskMemFree(name); CoTaskMemFree(link); d[i]->Release(); }
  CoTaskMemFree(d); a->Release(); std::sort(v.begin(), v.end(), [](const CamInfo &x, const CamInfo &y) { return x.port < y.port; }); return v; }

static const GUID kIID_IAMCameraControl = {0xC6E13370, 0x30AC, 0x11d0, {0xA1, 0x8C, 0x00, 0xA0, 0xC9, 0x11, 0x89, 0x56}};
static const GUID kIID_IAMVideoProcAmp = {0xC6E13360, 0x30AC, 0x11d0, {0xA1, 0x8C, 0x00, 0xA0, 0xC9, 0x11, 0x89, 0x56}};

class Cam {
 public:
  CamInfo info; string error, notes; std::atomic<long> frames{0}, bad{0}; std::atomic<double> last{0}, fps{0}; std::function<void(Shot)> sink;
  ~Cam() { stop(); }
  bool start(int fps_, int exp_, bool trig) {                       // exp in 0.1 ms
    exp = exp_; if (!mf_ready()) return fail("Media Foundation isn't available");
    IMFAttributes *a = nullptr; MFCreateAttributes(&a, 2); a->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID); a->SetString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, widen(info.node).c_str());
    HRESULT hr = MFCreateDeviceSource(a, &src); rel(a); if (FAILED(hr)) return fail("can't open (in use by another app?)", hr);
    cb = new Callback(this); IMFAttributes *ra = nullptr; MFCreateAttributes(&ra, 2); ra->SetUINT32(MF_READWRITE_DISABLE_CONVERTERS, TRUE); ra->SetUnknown(MF_SOURCE_READER_ASYNC_CALLBACK, cb);
    hr = MFCreateSourceReaderFromMediaSource(src, ra, &rd); rel(ra); if (FAILED(hr)) return fail("can't read from it", hr);
    IMFMediaType *best = nullptr; double br = 0;                                                    // 1280x800 MJPEG, the mode nearest the wanted rate (120 for trigger mode)
    for (DWORD i = 0;; i++) { IMFMediaType *t = nullptr; if (FAILED(rd->GetNativeMediaType((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, i, &t))) break; GUID sub{}; UINT32 w = 0, h = 0, nu = 0, de = 1; t->GetGUID(MF_MT_SUBTYPE, &sub); MFGetAttributeSize(t, MF_MT_FRAME_SIZE, &w, &h); MFGetAttributeRatio(t, MF_MT_FRAME_RATE, &nu, &de); double r = de ? double(nu) / de : 0;
      if (IsEqualGUID(sub, MFVideoFormat_MJPG) && w == 1280 && h == 800 && (!best || std::fabs(r - fps_) < std::fabs(br - fps_))) { rel(best); best = t; br = r; } else t->Release(); }
    if (!best) return fail("no 1280x800 MJPEG mode");
    rd->SetStreamSelection((DWORD)MF_SOURCE_READER_ALL_STREAMS, FALSE); rd->SetStreamSelection((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, TRUE);
    hr = rd->SetCurrentMediaType((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, best); rel(best); if (FAILED(hr)) return fail(hr == MF_E_INVALIDMEDIATYPE ? "camera refused the MJPEG mode" : "can't set the MJPEG mode", hr);
    char b[64]; snprintf(b, sizeof b, "mode 1280x800 MJPEG %.0f fps", br); notes = b;
    src->QueryInterface(kIID_IAMCameraControl, (void **)&cc); src->QueryInterface(kIID_IAMVideoProcAmp, (void **)&pa); if (!cc) notes += "; no camera controls (exposure / trigger)";
    on = true; t0 = mono_ms(); hr = rd->ReadSample((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, nullptr, nullptr, nullptr, nullptr); if (FAILED(hr)) return fail("stream won't start (USB bandwidth? try another port)", hr);
    sleep_ms(200); controls(); trigger(trig); return true; }                                        // settings after the stream starts: opening it resets them
  // Write a different value first: like on Linux, a camera that forgot its settings may be skipped as "unchanged" otherwise
  void controls() {
    long e = winexp(exp); cam_set(CameraControl_Exposure, e + 1, CameraControl_Flags_Manual); sleep_ms(20); if (!cam_set(CameraControl_Exposure, e, CameraControl_Flags_Manual)) notes += "; exposure not settable";
    for (auto p : {VideoProcAmp_Gain, VideoProcAmp_Sharpness, VideoProcAmp_BacklightCompensation}) { amp_set(p, 1); sleep_ms(20); amp_set(p, 0); }
    long v, f; if (pa && SUCCEEDED(pa->Get(VideoProcAmp_WhiteBalance, &v, &f))) pa->Set(VideoProcAmp_WhiteBalance, v, VideoProcAmp_Flags_Manual); }
  void exposure(int e) { exp = e; long w = winexp(e); cam_set(CameraControl_Exposure, w + 1, CameraControl_Flags_Manual); sleep_ms(20); cam_set(CameraControl_Exposure, w, CameraControl_Flags_Manual); }
  bool trigger(bool t) {                                                                            // the boards' trigger mode = the "focus, auto" flag
    long v = 0, f = 0; if (!cc || FAILED(cc->Get(CameraControl_Focus, &v, &f))) { error = "trigger mode: Windows' driver offers no focus control for this camera"; notes += "; trigger mode NOT available"; return false; }
    for (int i = 0; i < 5; i++) { cc->Set(CameraControl_Focus, v, t ? CameraControl_Flags_Manual : CameraControl_Flags_Auto); sleep_ms(50); cc->Set(CameraControl_Focus, v, t ? CameraControl_Flags_Auto : CameraControl_Flags_Manual); sleep_ms(50);
      if (SUCCEEDED(cc->Get(CameraControl_Focus, &v, &f)) && bool(f & CameraControl_Flags_Auto) == t) { notes += t ? "; trigger mode on" : "; trigger mode off"; return true; } }
    error = "trigger mode didn't stick"; return false; }
  void stop() {
    on = false; if (rd) { flushed = false; if (SUCCEEDED(rd->Flush((DWORD)MF_SOURCE_READER_ALL_STREAMS))) for (int i = 0; i < 200 && !flushed; i++) sleep_ms(10); }   // cancels the waiting read; OnFlush says it's done
    if (cc) { long v, f; if (SUCCEEDED(cc->Get(CameraControl_Focus, &v, &f))) cc->Set(CameraControl_Focus, v, CameraControl_Flags_Manual); }                 // trigger mode off: free-running again for other apps
    rel(cc); rel(pa); rel(rd); if (src) { src->Shutdown(); rel(src); } if (cb) { cb->c = nullptr; cb->Release(); cb = nullptr; } }
  bool alive() const { return on && !lost; }

 private:
  struct Callback : IMFSourceReaderCallback {
    std::atomic<ULONG> ref{1}; Cam *c; explicit Callback(Cam *k) : c(k) {}
    STDMETHODIMP QueryInterface(REFIID iid, void **p) override { if (IsEqualIID(iid, IID_IUnknown) || IsEqualIID(iid, IID_IMFSourceReaderCallback)) { *p = static_cast<IMFSourceReaderCallback *>(this); AddRef(); return S_OK; } *p = nullptr; return E_NOINTERFACE; }
    STDMETHODIMP_(ULONG) AddRef() override { return ++ref; }
    STDMETHODIMP_(ULONG) Release() override { ULONG r = --ref; if (!r) delete this; return r; }
    STDMETHODIMP OnReadSample(HRESULT hr, DWORD, DWORD flags, LONGLONG, IMFSample *s) override { if (c) c->got(hr, flags, s); return S_OK; }
    STDMETHODIMP OnFlush(DWORD) override { if (c) c->flushed = true; return S_OK; }
    STDMETHODIMP OnEvent(DWORD, IMFMediaEvent *) override { return S_OK; } };
  IMFMediaSource *src = nullptr; IMFSourceReader *rd = nullptr; IAMCameraControl *cc = nullptr; IAMVideoProcAmp *pa = nullptr; Callback *cb = nullptr;
  int exp = 9; std::atomic<bool> on{false}, lost{false}, flushed{false}; double t0 = 0; long n0 = 0, seq = 0;
  static long winexp(int e) { return std::lround(std::log2(std::max(e, 1) * 1e-4)); }               // 0.1 ms units -> log2 seconds: 9 (0.9 ms) -> -10 (0.98 ms)
  bool cam_set(long p, long v, long f) { if (!cc) return false; long lo, hi, st, def, fl; if (SUCCEEDED(cc->GetRange(p, &lo, &hi, &st, &def, &fl))) v = std::clamp(v, lo, hi); return SUCCEEDED(cc->Set(p, v, f)); }
  bool amp_set(long p, long v) { if (!pa) return false; long lo, hi, st, def, fl; if (FAILED(pa->GetRange(p, &lo, &hi, &st, &def, &fl))) return false; return SUCCEEDED(pa->Set(p, std::clamp(v, lo, hi), VideoProcAmp_Flags_Manual)); }
  bool fail(const char *w, HRESULT hr = S_OK) { char b[32] = ""; if (hr != S_OK) snprintf(b, sizeof b, " (0x%08lx)", (unsigned long)hr); error = string(w) + b; on = false; rel(cc); rel(pa); rel(rd); if (src) { src->Shutdown(); rel(src); } if (cb) { cb->c = nullptr; cb->Release(); cb = nullptr; } return false; }
  void got(HRESULT hr, DWORD flags, IMFSample *s) {                                                  // on a Media Foundation worker thread
    double t = mono_ms(); if (t - t0 > 1000) { fps = (frames - n0) * 1e3 / (t - t0); n0 = frames; t0 = t; }
    if (!on) return; if (FAILED(hr) || (flags & MF_SOURCE_READERF_ERROR)) { lost = true; error = "unplugged"; fps = 0; return; }
    if (s) { IMFMediaBuffer *b = nullptr; if (SUCCEEDED(s->ConvertToContiguousBuffer(&b))) { BYTE *p = nullptr; DWORD n = 0; if (SUCCEEDED(b->Lock(&p, nullptr, &n))) {
          bool ok = n > 100 && p[0] == 0xFF && p[1] == 0xD8; Shot sh; if (ok) { sh.jpg = std::make_shared<const vector<uint8_t>>(p, p + n); sh.ts = t; sh.seq = ++seq; } b->Unlock();
          if (ok) { frames++; last = t; if (sink) sink(std::move(sh)); } else bad++; } b->Release(); } }
    if (on && rd) rd->ReadSample((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, nullptr, nullptr, nullptr, nullptr); }      // ask for the next one
};

// firmware/trigger_nano on its COM port (CH340 clone, or a genuine Arduino)
class Nano {
 public:
  string error, banner, port; ~Nano() { close_(); }
  bool open_() {
    close_(); error = "not plugged in"; HDEVINFO di = SetupDiGetClassDevsW(&GUID_DEVCLASS_PORTS, nullptr, nullptr, DIGCF_PRESENT); SP_DEVINFO_DATA d{}; d.cbSize = sizeof d;
    if (di != INVALID_HANDLE_VALUE) for (DWORD i = 0; h == INVALID_HANDLE_VALUE && SetupDiEnumDeviceInfo(di, i, &d); i++) {
      wchar_t hw[1024] = {}, fn[256] = {}; SetupDiGetDeviceRegistryPropertyW(di, &d, SPDRP_HARDWAREID, nullptr, (PBYTE)hw, sizeof hw - 4, nullptr); SetupDiGetDeviceRegistryPropertyW(di, &d, SPDRP_FRIENDLYNAME, nullptr, (PBYTE)fn, sizeof fn - 2, nullptr);
      std::wstring H = upper(hw), F = fn; if (H.find(L"VID_1A86") == std::wstring::npos && H.find(L"VID_2341") == std::wstring::npos && H.find(L"VID_2A03") == std::wstring::npos) continue;   // CH340 / Arduino
      size_t a = F.rfind(L"(COM"), b = F.find(L')', a); if (a == std::wstring::npos || b == std::wstring::npos) continue; std::wstring com = F.substr(a + 1, b - a - 1);
      h = CreateFileW((L"\\\\.\\" + com).c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
      if (h == INVALID_HANDLE_VALUE) { error = narrow(com.c_str()) + " is in use (Arduino IDE serial monitor open?)"; continue; }
      DCB c{}; c.DCBlength = sizeof c; GetCommState(h, &c); c.BaudRate = 115200; c.ByteSize = 8; c.Parity = NOPARITY; c.StopBits = ONESTOPBIT; c.fBinary = TRUE; c.fOutxCtsFlow = c.fOutxDsrFlow = FALSE; c.fDtrControl = DTR_CONTROL_ENABLE; c.fRtsControl = RTS_CONTROL_ENABLE; SetCommState(h, &c); port = narrow(com.c_str()); }
    if (di != INVALID_HANDLE_VALUE) SetupDiDestroyDeviceInfoList(di); if (h == INVALID_HANDLE_VALUE) return false;
    double end = mono_ms() + 3000; while (mono_ms() < end && banner.find('\n') == string::npos) banner += rx(100);       // opening resets the Nano (DTR): it introduces itself after the bootloader
    if (banner.find("scanner sync") == string::npos) { string s = cmd("?"); if (s.find("Hz") == string::npos) { error = "answers on " + port + ", but isn't running trigger_nano (or no answer)"; close_(); return false; } }
    error.clear(); return true; }
  bool ok() const { return h != INVALID_HANDLE_VALUE; }
  string cmd(const string &c) { if (!ok()) return ""; rx(0); string l = c + "\n"; DWORD w = 0; if (!WriteFile(h, l.data(), (DWORD)l.size(), &w, nullptr) || w != l.size()) { error = "lost"; close_(); return ""; } string s; double end = mono_ms() + 500; while (mono_ms() < end && s.find('\n') == string::npos) s += rx(50); if (s.empty()) error = "no reply"; return s.substr(0, s.find('\r')); }
  void close_() { if (h != INVALID_HANDLE_VALUE) CloseHandle(h); h = INVALID_HANDLE_VALUE; banner.clear(); }
 private:
  HANDLE h = INVALID_HANDLE_VALUE;
  string rx(int ms) {                                                                               // whatever is there, waiting up to ms for the first byte
    COMMTIMEOUTS t{}; t.ReadIntervalTimeout = MAXDWORD; if (ms > 0) { t.ReadTotalTimeoutMultiplier = MAXDWORD; t.ReadTotalTimeoutConstant = ms; } SetCommTimeouts(h, &t);
    char d[256]; DWORD n = 0; if (!ReadFile(h, d, sizeof d, &n, nullptr)) return ""; return string(d, n); }
};
}  // namespace rig
