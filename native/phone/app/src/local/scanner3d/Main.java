package local.scanner3d;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.ContentValues;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.net.Uri;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.provider.MediaStore;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.webkit.WebChromeClient;
import android.webkit.WebResourceRequest;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.json.JSONArray;
import org.json.JSONObject;

/** The app: native screens over the scanning engine (Engine.java). Only calibration is a page (shown in a WebView). */
public class Main extends Activity {
    static final int BG = 0xff111418, PANEL = 0xdd14181e, TEXT = 0xffe8eaed, MUTED = 0xff9aa3ad, RED = 0xffe5484d, YEL = 0xfff5a524, GRN = 0xff30a46c;
    static final int[] LV = {0xe5484d, 0xe5484d, 0xf5a524, 0xc9d94c, 0x30a46c};           // coverage colours: seen 1x, 3x, 6x, 12x+
    Engine eng; SharedPreferences prefs; HandlerThread ioT; Handler io; FrameLayout root; boolean resumed;
    enum Screen { MENU, SCAN, LIBRARY, VIEWER, CALIB, LASER } Screen screen = Screen.MENU, libBack = Screen.MENU;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b); synchronized (Engine.LIFE) { windows++; }
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        prefs = getSharedPreferences("s", MODE_PRIVATE); eng = new Engine(this, prefs.getString("mode", "auto"));
        ioT = new HandlerThread("io"); ioT.start(); io = new Handler(ioT.getLooper());
        root = new FrameLayout(this); root.setBackgroundColor(BG); root.setFitsSystemWindows(true); setContentView(root);
        buildMenu(); buildScan(); buildLibrary(); buildViewer(); buildLaser();
        show(Screen.MENU); startEngine();
    }
    void startEngine() {
        menuNote.setText("Starting the scanner...");
        io.post(() -> { final String[] err = {""}; Thread t = new Thread(() -> err[0] = eng.start()); t.start();
            while (t.isAlive()) { String s = eng.status; runOnUiThread(() -> { if (!s.isEmpty()) menuNote.setText(s); }); try { t.join(300); } catch (InterruptedException e) { break; } }
            runOnUiThread(() -> menuNote.setText(err[0])); });
    }

    // ------------------------------------------------------------------ helpers
    int dp(int v) { return Math.round(v * getResources().getDisplayMetrics().density); }
    Button btn(String t, View.OnClickListener f) { Button x = new Button(this); x.setText(t); x.setAllCaps(false); x.setTextSize(15); x.setTextColor(TEXT); x.setBackground(round(0xff1d232b, 0xff39414b, 10)); x.setPadding(dp(14), dp(8), dp(14), dp(8)); x.setMinHeight(0); x.setMinimumHeight(0); x.setOnClickListener(f); return x; }
    GradientDrawable round(int fill, int stroke, int r) { GradientDrawable g = new GradientDrawable(); g.setColor(fill); g.setCornerRadius(dp(r)); if (stroke != 0) g.setStroke(dp(1), stroke); return g; }
    TextView text(float sp, int color) { TextView t = new TextView(this); t.setTextSize(sp); t.setTextColor(color); return t; }
    LinearLayout row() { LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.HORIZONTAL); l.setGravity(Gravity.CENTER_VERTICAL); return l; }
    LinearLayout col() { LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); return l; }
    LinearLayout.LayoutParams gap() { LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(-2, -2); p.setMarginEnd(dp(8)); return p; }
    FrameLayout.LayoutParams at(int gravity, int l, int t, int r, int bt) { FrameLayout.LayoutParams p = new FrameLayout.LayoutParams(-2, -2, gravity); p.setMargins(dp(l), dp(t), dp(r), dp(bt)); return p; }
    void toast(String s) { runOnUiThread(() -> Toast.makeText(this, s, Toast.LENGTH_LONG).show()); }
    static byte[] rgb(int c) { return new byte[]{(byte) (c >> 16), (byte) (c >> 8), (byte) c}; }
    static float[] floats(byte[] b, int off, int n) { float[] f = new float[n]; ByteBuffer.wrap(b, off, n * 4).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer().get(f); return f; }
    static int u32(byte[] b, int off) { return ByteBuffer.wrap(b, off, 4).order(ByteOrder.LITTLE_ENDIAN).getInt(); }

    void show(Screen s) {
        Screen old = screen; screen = s;
        View v = s == Screen.MENU ? menu : s == Screen.SCAN ? scan : s == Screen.LIBRARY ? lib : s == Screen.VIEWER ? viewer : s == Screen.LASER ? laserV : calibView();
        for (int i = 0; i < root.getChildCount(); i++) { View c = root.getChildAt(i); c.setVisibility(c == v ? View.VISIBLE : View.GONE); }
        if (old == Screen.SCAN && s != Screen.SCAN && camsOpen) closeCams();
        if (s == Screen.SCAN) { scanCloud.onResume(); pollScan(); } else scanCloud.onPause();
        if (s == Screen.VIEWER) viewCloud.onResume(); else viewCloud.onPause();
        if (s == Screen.LIBRARY) loadLibrary();
        if (s == Screen.LASER && old != Screen.LASER) openLaser(lcWhich); if (old == Screen.LASER && s != Screen.LASER) io.post(() -> eng.cmd("laser_check", "off"));
    }

    // ------------------------------------------------------------------ menu
    View menu; TextView menuNote; Button modeBtn;
    void buildMenu() {
        LinearLayout m = col(); m.setGravity(Gravity.CENTER); m.setPadding(dp(32), dp(32), dp(32), dp(32));
        TextView t = text(28, Color.WHITE); t.setText("3D Scanner"); t.setGravity(Gravity.CENTER); m.addView(t);
        menuNote = text(15, 0xffb4bcc4); menuNote.setGravity(Gravity.CENTER); menuNote.setPadding(0, dp(12), 0, dp(20)); m.addView(menuNote);
        for (Object[] o : new Object[][]{{"Scan", Screen.SCAN}, {"Past scans", Screen.LIBRARY}, {"Calibrate", Screen.CALIB}, {"Laser check", Screen.LASER}}) {
            Button x = btn((String) o[0], v -> { if (o[1] == Screen.LIBRARY) libBack = Screen.MENU; show((Screen) o[1]); }); x.setTextSize(18); LinearLayout.LayoutParams l = new LinearLayout.LayoutParams(dp(280), dp(60)); l.topMargin = dp(10); m.addView(x, l); }
        modeBtn = btn("", v -> { String md = eng.mode.equals("auto") ? "noroot" : eng.mode.equals("noroot") ? "root" : "auto"; prefs.edit().putString("mode", md).apply(); eng.mode = md; showMode();
            menuNote.setText("Restarting the scanner..."); io.post(() -> { eng.stop(); runOnUiThread(this::startEngine); }); });
        modeBtn.setTextSize(13); LinearLayout.LayoutParams l = new LinearLayout.LayoutParams(dp(280), dp(52)); l.topMargin = dp(10); m.addView(modeBtn, l); showMode();
        menu = m; root.addView(m, new FrameLayout.LayoutParams(-1, -1));
    }
    void showMode() { modeBtn.setText(eng.mode.equals("auto") ? "Mode: automatic (root if available)" : eng.mode.equals("noroot") ? "Mode: without root" : "Mode: with root"); }

    // ------------------------------------------------------------------ live scan
    View scan; CloudView scanCloud; TextView hud, stateTv, lost, msgs; Gauge gDist, gSpeed; Button goBtn, followBtn, laserBtn; String laserPick = "auto"; long laserTap = 0; View camsView; ImageView[] camImg = new ImageView[2]; TextView[] camLbl = new TextView[2];
    boolean camsOpen, follow, busyCmd, polling, picsPolling; int nVox, nLev, epoch = -1; boolean viewSet; float sc = 60; JSONObject st;
    void buildScan() {
        FrameLayout f = new FrameLayout(this); scanCloud = new CloudView(this); f.addView(scanCloud, new FrameLayout.LayoutParams(-1, -1));
        hud = text(12.5f, TEXT); hud.setTypeface(Typeface.MONOSPACE); hud.setBackground(round(PANEL, 0, 10)); hud.setPadding(dp(10), dp(8), dp(10), dp(8)); f.addView(hud, at(Gravity.TOP | Gravity.START, 10, 10, 0, 0));
        stateTv = text(13, TEXT); stateTv.setBackground(round(PANEL, 0, 10)); stateTv.setPadding(dp(10), dp(6), dp(10), dp(6)); f.addView(stateTv, at(Gravity.TOP | Gravity.END, 0, 10, 10, 0));
        lost = text(24, Color.WHITE); lost.setText("TRACKING LOST\nmove back over dots it has seen"); lost.setGravity(Gravity.CENTER); lost.setTypeface(Typeface.DEFAULT_BOLD); lost.setBackground(round(RED, 0, 12)); lost.setPadding(dp(20), dp(12), dp(20), dp(12)); lost.setVisibility(View.GONE); f.addView(lost, at(Gravity.CENTER, 0, 0, 0, 120));
        // cameras overlay (under the bottom controls, over the 3D view)
        ScrollView cs = new ScrollView(this); cs.setBackgroundColor(BG); LinearLayout cl = col(); cl.setPadding(dp(10), dp(10), dp(10), dp(330));
        for (int i = 0; i < 2; i++) { camLbl[i] = text(13, TEXT); camLbl[i].setText(i == 0 ? "Camera A (left)" : "Camera B (right)"); cl.addView(camLbl[i]); camImg[i] = new ImageView(this); camImg[i].setBackgroundColor(Color.BLACK); camImg[i].setScaleType(ImageView.ScaleType.FIT_CENTER);
            LinearLayout.LayoutParams ip = new LinearLayout.LayoutParams(-1, getResources().getDisplayMetrics().widthPixels * 800 / 1280); ip.bottomMargin = dp(10); cl.addView(camImg[i], ip); }
        LinearLayout ctl = row(); for (String[] c : new String[][]{{"Swap A / B", "swap", ""}, {"Darker", "exp", "-1"}, {"Brighter", "exp", "1"}}) ctl.addView(btn(c[0], v -> io.post(() -> eng.cmd(c[1], c[2]))), gap()); cl.addView(ctl);
        LinearLayout ctl2 = row(); ctl2.setPadding(0, dp(8), 0, 0); ctl2.addView(btn("Test lasers", v -> io.post(() -> eng.cmd("lasers", ""))), gap()); ctl2.addView(btn("Find cameras again", v -> io.post(() -> eng.cmd("rescan", "")))); cl.addView(ctl2);
        cs.addView(cl); camsView = cs; camsView.setVisibility(View.GONE); f.addView(camsView, new FrameLayout.LayoutParams(-1, -1));
        LinearLayout bottom = col(); bottom.setPadding(dp(10), 0, dp(10), dp(10));
        msgs = text(13, TEXT); msgs.setBackground(round(PANEL, 0, 10)); msgs.setPadding(dp(10), dp(6), dp(10), dp(6)); msgs.setVisibility(View.GONE); LinearLayout.LayoutParams mp = new LinearLayout.LayoutParams(-1, -2); mp.bottomMargin = dp(8); bottom.addView(msgs, mp);
        gDist = new Gauge("Distance", new float[]{.2f, .15f, .3f, .15f, .2f}, new int[]{RED, YEL, GRN, YEL, RED}); gSpeed = new Gauge("Sweep speed", new float[]{.4f, .4f, .2f}, new int[]{GRN, YEL, RED});
        for (Gauge g : new Gauge[]{gDist, gSpeed}) { LinearLayout.LayoutParams gp = new LinearLayout.LayoutParams(-1, dp(52)); gp.bottomMargin = dp(6); bottom.addView(g, gp); }
        LinearLayout r1 = row(); r1.setGravity(Gravity.END); followBtn = btn("Follow scanner", v -> { follow = !follow; followBtn.setTextColor(follow ? GRN : TEXT); }); laserBtn = btn("Lasers: auto", v -> { laserPick = laserPick.equals("auto") ? "fast" : laserPick.equals("fast") ? "detail" : "auto"; laserTap = System.currentTimeMillis(); laserBtn.setText("Lasers: " + laserPick); final String nx = laserPick; io.post(() -> eng.cmd("laser_mode", nx)); });
        r1.addView(laserBtn, gap()); r1.addView(followBtn, gap()); r1.addView(btn("Reset view", v -> { viewSet = false; follow = false; followBtn.setTextColor(TEXT); }));
        LinearLayout r2 = row(); goBtn = btn("Start scan", v -> startStop()); r2.addView(goBtn, gap()); r2.addView(btn("Cameras", v -> { if (camsOpen) closeCams(); else openCams(); }), gap()); r2.addView(btn("Past scans", v -> { libBack = Screen.SCAN; show(Screen.LIBRARY); }));
        LinearLayout.LayoutParams rp = new LinearLayout.LayoutParams(-1, -2); rp.bottomMargin = dp(8); bottom.addView(r1, rp); bottom.addView(r2);
        f.addView(bottom, new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM));
        scan = f; root.addView(f, new FrameLayout.LayoutParams(-1, -1));
    }
    void openCams() { camsOpen = true; camsView.setVisibility(View.VISIBLE); io.post(() -> eng.cmd("preview", "1")); pollPics(); }
    void closeCams() { camsOpen = false; camsView.setVisibility(View.GONE); io.post(() -> eng.cmd("preview", "0")); }
    void pollPics() {
        if (!camsOpen || screen != Screen.SCAN || !resumed || picsPolling) return; picsPolling = true;
        io.post(() -> { for (int i = 0; i < 2; i++) { Engine.Res r = eng.call("GET /preview?cam=" + i); if (r != null && r.code == 200) { Bitmap bm = BitmapFactory.decodeByteArray(r.body, 0, r.body.length); final int k = i; runOnUiThread(() -> camImg[k].setImageBitmap(bm)); } }
            io.postDelayed(() -> runOnUiThread(() -> { picsPolling = false; pollPics(); }), 200); });
    }
    void startStop() {
        if (st == null || busyCmd) return; String s = st.optString("state"); busyCmd = true; goBtn.setEnabled(false); if (camsOpen) closeCams();
        io.post(() -> { eng.cmd(s.equals("scanning") ? "stop" : "start", ""); busyCmd = false; });
    }
    void pollScan() {
        if (screen != Screen.SCAN || !resumed || polling) return; polling = true;
        io.post(() -> {
            JSONObject s = eng.json("/status");                                                 // (not quiet: this screen keeps the rig awake)
            boolean busy = false;
            if (s != null) {
                busy = s.optString("state").equals("scanning") || s.optString("state").equals("finishing");
                int ep = s.optInt("epoch", 0); if (ep != epoch) { epoch = ep; nVox = 0; nLev = 0; scanCloud.clear(); }
                if (busy || s.optInt("voxels") != nVox) {
                    Engine.Res v = eng.call("GET /voxels?since=" + nVox); if (v != null && v.body.length >= 4) { int k = u32(v.body, 0); if (k > 0 && v.body.length >= 4 + 12 * k) { byte[] c = rgb(LV[1]); scanCloud.add(floats(v.body, 4, 3 * k), k, c[0], c[1], c[2]); nVox += k; } }
                    Engine.Res l = eng.call("GET /levels?since=" + nLev); if (l != null && l.body.length >= 4) { int m = u32(l.body, 0); for (int j = 0; j < m && 12 + 8 * j <= l.body.length; j++) { int i = u32(l.body, 4 + 8 * j), lv = Math.min(u32(l.body, 8 + 8 * j), 4); byte[] c = rgb(LV[lv]); scanCloud.colour(i, c[0], c[1], c[2]); } nLev += m; }
                }
                if (busy) { recent[recentI++ % recent.length] = nVox; scanCloud.setFresh(recent[recentI % recent.length]); } else scanCloud.setFresh(Integer.MAX_VALUE);    // the last ~0.6 s of new surface glows
                final JSONObject ss = s; runOnUiThread(() -> scanUi(ss));
            } else runOnUiThread(() -> { stateTv.setText("starting…"); hud.setText("Waiting for the scanner"); });
            final boolean b = busy; io.postDelayed(() -> runOnUiThread(() -> { polling = false; pollScan(); }), b ? 150 : 700);
        });
    }
    final int[] recent = new int[4]; int recentI = 0; boolean wasLost = false;
    void buzz(long[] pattern) { try { android.os.Vibrator v = getSystemService(android.os.Vibrator.class); if (v != null && v.hasVibrator()) v.vibrate(android.os.VibrationEffect.createWaveform(pattern, -1)); } catch (Exception e) { } }
    void scanUi(JSONObject s) {
        st = s; String state = s.optString("state"); boolean run = state.equals("scanning"), replay = !s.optString("replay").isEmpty();
        stateTv.setText(replay ? "replay" : state); double okf = s.optDouble("ok_frac", 0);
        hud.setText(String.format(Locale.US, "Frame      %d / %d\nTracking   %s · %.1f%%\nDots       %d\nProcessing %.1f / %d fps%s\nSurface    %dk voxels @ %s mm\nDone       %.1f%%\nLasers     %s",
            s.optInt("frame"), s.optInt("frames"), s.optBoolean("tracking") ? "OK" : "LOST", okf * 100, s.optInt("matches"), s.optDouble("fps_done"), s.optInt("fps_in"), s.optInt("dropped") > 0 ? " · " + s.optInt("dropped") + " skipped" : "", nVox / 1000, s.optString("voxel_mm"), s.optDouble("done_pct"),
            (s.optString("laser_mode").equals("detail") ? "detail, slow down" : "fast, both") + (s.optBoolean("laser_auto", true) ? " (auto)" : "") + (s.optInt("pattern", 1) == 2 ? " · 2 of 3 frames" : "")));
        if (laserBtn != null && System.currentTimeMillis() - laserTap > 2500) { laserPick = s.optString("laser_choice", laserPick); laserBtn.setText("Lasers: " + laserPick); }      // the engine's choice, unless just tapped
        boolean isLost = run && !s.optBoolean("tracking") && s.optInt("lost_for") > 3; lost.setVisibility(isLost ? View.VISIBLE : View.GONE);
        if (isLost != wasLost) { buzz(isLost ? new long[]{0, 120, 80, 120} : new long[]{0, 30}); wasLost = isLost; }        // lost: double buzz; found again: a tick (no need to watch the screen)
        StringBuilder m = new StringBuilder(); JSONArray ms = s.optJSONArray("messages"); for (int i = 0; ms != null && i < ms.length(); i++) m.append(i > 0 ? "\n" : "").append(ms.optJSONObject(i).optString("text")); msgs.setText(m); msgs.setVisibility(m.length() > 0 ? View.VISIBLE : View.GONE);
        if (s.has("dist_mm") && !s.isNull("dist_mm")) { double r = s.optDouble("dist_mm") / s.optDouble("dist_target", 400), e = Math.abs(r - 1); gDist.set((float) (r - .5), e <= .15 ? GRN : e <= .3 ? YEL : RED, s.optInt("dist_mm") + " mm · " + (e <= .15 ? "good" : r < 1 ? "too close" : "too far")); } else gDist.set(-1, MUTED, "–");
        double sr = s.optDouble("speed_mm_s", 0) / s.optDouble("speed_ok", 120); gSpeed.set((float) (sr / 2.5), sr <= 1 ? GRN : sr <= 2 ? YEL : RED, Math.round(s.optDouble("speed_mm_s", 0)) + " mm/s · " + (sr <= 1 ? "good" : sr <= 2 ? "a bit fast" : "too fast"));
        goBtn.setText(run ? (replay ? "Stop replay" : "Stop + save") : state.equals("finishing") ? (replay ? "Finishing…" : "Saving…") : "Start scan"); goBtn.setEnabled(!busyCmd && (run || s.optBoolean("ready")) && !state.equals("finishing"));
        JSONArray cams = s.optJSONArray("cams"); for (int i = 0; cams != null && i < 2 && i < cams.length(); i++) { JSONObject c = cams.optJSONObject(i); camLbl[i].setText(String.format(Locale.US, "Camera %s (%s) · %d fps · %d dots · exposure %.1f ms", i == 0 ? "A" : "B", i == 0 ? "left" : "right", c.optInt("fps"), c.optInt("dots"), c.optInt("exp") / 10.0)); }
        JSONArray bd = s.optJSONArray("bounds"); if (!viewSet && bd != null) { JSONArray lo = bd.optJSONArray(0), hi = bd.optJSONArray(1); float cx = (float) (lo.optDouble(0) + hi.optDouble(0)) / 2, cy = (float) (lo.optDouble(1) + hi.optDouble(1)) / 2, cz = (float) (lo.optDouble(2) + hi.optDouble(2)) / 2;
            float r = (float) Math.sqrt(Math.pow(hi.optDouble(0) - lo.optDouble(0), 2) + Math.pow(hi.optDouble(1) - lo.optDouble(1), 2) + Math.pow(hi.optDouble(2) - lo.optDouble(2), 2)); scanCloud.fit(cx, cy, cz, r / 2); scanCloud.setPointMm((float) s.optDouble("voxel_mm", 2) * 1.6f); sc = Math.max(20, r * .06f); viewSet = true; }
        JSONArray T = s.optJSONArray("pose"); if (T != null) { float[] t = new float[16]; for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) t[4 * i + j] = (float) T.optJSONArray(i).optDouble(j); scanCloud.setLines(frustum(t, sc));
            if (follow && run) scanCloud.follow(t[3] + t[2] * sc * 4, t[7] + t[6] * sc * 4, t[11] + t[10] * sc * 4, .3f); }
    }
    static float[] frustum(float[] T, float s) {                                                  // a small pyramid along the scanner's +z, placed by its pose (rows)
        float[][] p = {{0, 0, 0}, {-s * .5f, -s * .32f, s}, {s * .5f, -s * .32f, s}, {s * .5f, s * .32f, s}, {-s * .5f, s * .32f, s}}; int[] e = {0, 1, 0, 2, 0, 3, 0, 4, 1, 2, 2, 3, 3, 4, 4, 1}; float[] o = new float[e.length * 3];
        for (int k = 0; k < e.length; k++) { float[] q = p[e[k]]; for (int i = 0; i < 3; i++) o[3 * k + i] = T[4 * i] * q[0] + T[4 * i + 1] * q[1] + T[4 * i + 2] * q[2] + T[4 * i + 3]; } return o;
    }

    /** A bar with coloured zones and a marker (distance / speed). */
    class Gauge extends View {
        final String label; final float[] w; final int[] c; float frac = -1; int vc = MUTED; String val = "–"; final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        Gauge(String label, float[] w, int[] c) { super(Main.this); this.label = label; this.w = w; this.c = c; setBackground(round(PANEL, 0, 10)); }
        void set(float f, int color, String v) { frac = f; vc = color; val = v; invalidate(); }
        @Override protected void onDraw(Canvas g) {
            float W = getWidth(), pad = dp(12), y = getHeight() - dp(16), bw = W - 2 * pad, x = pad; p.setTextSize(dp(13)); p.setColor(MUTED); g.drawText(label, pad, dp(19), p);
            p.setColor(vc); p.setFakeBoldText(true); g.drawText(val, W - pad - p.measureText(val), dp(19), p); p.setFakeBoldText(false);
            for (int i = 0; i < w.length; i++) { p.setColor(c[i]); g.drawRect(x, y - dp(4), x + w[i] * bw, y + dp(4), p); x += w[i] * bw; }
            if (frac >= 0) { float mx = pad + Math.max(0, Math.min(1, frac)) * bw; p.setColor(Color.WHITE); g.drawRect(mx - dp(2), y - dp(9), mx + dp(2), y + dp(9), p); }
        }
    }

    // ------------------------------------------------------------------ past scans
    View lib; LinearLayout libList; TextView libNote;
    void buildLibrary() {
        ScrollView s = new ScrollView(this); LinearLayout l = col(); l.setPadding(dp(12), dp(14), dp(12), dp(30));
        LinearLayout h = row(); TextView t = text(22, TEXT); t.setText("Past scans"); t.setTypeface(Typeface.DEFAULT_BOLD); h.addView(t, new LinearLayout.LayoutParams(0, -2, 1));
        h.addView(btn("Calibrate", v -> show(Screen.CALIB)), gap()); h.addView(btn("Scanner", v -> show(Screen.SCAN))); l.addView(h);
        libNote = text(14, MUTED); libNote.setPadding(0, dp(10), 0, 0); l.addView(libNote); libList = col(); l.addView(libList); s.addView(l); lib = s; root.addView(s, new FrameLayout.LayoutParams(-1, -1));
    }
    static String when(String name) {
        Matcher m = Pattern.compile("^scan_(\\d{8})_(\\d{6})").matcher(name); if (!m.find()) return name;
        try { Date d = new SimpleDateFormat("yyyyMMddHHmmss", Locale.US).parse(m.group(1) + m.group(2)); return new SimpleDateFormat("EEE d MMM, HH:mm", Locale.getDefault()).format(d); } catch (Exception e) { return name; }
    }
    static String bytes(long b) { return b >= 1e9 ? String.format(Locale.US, "%.1f GB", b / 1e9) : b >= 1e6 ? String.format(Locale.US, "%.0f MB", b / 1e6) : String.format(Locale.US, "%.0f kB", b / 1e3); }
    static String meta(JSONObject s) {
        StringBuilder o = new StringBuilder(); long p = s.optLong("points", -1); if (p >= 0) o.append(p >= 1e6 ? String.format(Locale.US, "%.1fM points", p / 1e6) : (p / 1000) + "k points");
        Matcher t = Pattern.compile("in ([\\d.]+) s").matcher(s.optString("summary")), k = Pattern.compile("tracked \\d+ \\(([\\d.]+)%\\)").matcher(s.optString("summary"));
        if (t.find()) { long sec = Math.round(Double.parseDouble(t.group(1))); o.append(" · ").append(sec >= 60 ? (sec / 60) + " min " + (sec % 60) + " s" : sec + " s"); }
        if (k.find()) o.append(" · ").append(k.group(1)).append("% tracked"); if (p < 0) o.append(s.optBoolean("busy") ? "scanning now" : "no cloud saved");
        long b = s.optLong("bytes", -1); if (b >= 0) o.append("\nUses ").append(bytes(b)).append(" on the phone"); return o.toString();
    }
    void loadLibrary() {
        libNote.setText("Loading…");
        io.post(() -> { JSONArray a = eng.jsonArray("/scans"); JSONObject sto = a == null ? null : eng.json("/storage"); runOnUiThread(() -> {
            libList.removeAllViews(); if (a == null) { libNote.setText("Can't reach the scanner (still starting?)"); io.postDelayed(() -> runOnUiThread(() -> { if (screen == Screen.LIBRARY) loadLibrary(); }), 800); return; }
            String note = a.length() == 0 ? "No saved scans yet." : ""; libNote.setTextColor(MUTED);
            if (sto != null && sto.optLong("free", -1) >= 0) { long fr = sto.optLong("free"); note = (note.isEmpty() ? "" : note + "\n") + "Scans use " + bytes(sto.optLong("scans")) + " · " + bytes(fr) + " free on the phone";
                if (fr < 3e9) { note += "\nRunning low: a 5-minute scan takes about 1 GB. Export what you want to keep, then delete it here."; libNote.setTextColor(YEL); } }
            libNote.setText(note);
            for (int i = 0; i < a.length(); i++) libList.addView(card(a.optJSONObject(i))); }); });
    }
    View card(JSONObject s) {
        String name = s.optString("name"); boolean busy = s.optBoolean("busy"), raw = s.optBoolean("raw"); long pts = s.optLong("points", -1);
        LinearLayout c = col(); c.setBackground(round(0xff1a1f26, 0xff262d36, 12)); c.setPadding(dp(14), dp(12), dp(14), dp(12)); LinearLayout.LayoutParams cp = new LinearLayout.LayoutParams(-1, -2); cp.topMargin = dp(10); c.setLayoutParams(cp);
        TextView t = text(16, TEXT); t.setTypeface(Typeface.DEFAULT_BOLD); t.setText(when(name)); c.addView(t); TextView m = text(13, MUTED); m.setText(meta(s)); c.addView(m);
        LinearLayout b = row(); b.setPadding(0, dp(10), 0, 0);
        Button view = btn("View", v -> openViewer(name, when(name) + " · " + meta(s))), rep = btn("Replay", v -> io.post(() -> { eng.cmd("replay", name); runOnUiThread(() -> { viewSet = false; show(Screen.SCAN); }); })),
               ex = btn("Export", v -> exportDialog(s)), del = btn("Delete", v -> deleteScan(name)); del.setTextColor(0xffff9a9d);
        view.setEnabled(pts > 0 && !busy); rep.setEnabled(raw && !busy); ex.setEnabled(!busy); del.setEnabled(!busy); for (Button x : new Button[]{view, rep, ex, del}) { x.setPadding(dp(4), dp(8), dp(4), dp(8)); x.setMaxLines(1); LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, android.view.ViewGroup.LayoutParams.WRAP_CONTENT, 1); lp.setMargins(dp(3), 0, dp(3), 0); b.addView(x, lp); } c.addView(b); return c;
    }
    void deleteScan(String name) {
        new AlertDialog.Builder(this).setTitle("Delete this scan?").setMessage("The scan from " + when(name) + ", its cloud and all its recorded images are removed from the phone.")
            .setPositiveButton("Delete", (d, w) -> io.post(() -> { eng.cmd("delete", name); for (int i = 0; i < 40; i++) { JSONArray a = eng.jsonArray("/scans"); boolean gone = a != null; for (int k = 0; a != null && k < a.length(); k++) gone &= !a.optJSONObject(k).optString("name").equals(name); if (gone) break; try { Thread.sleep(300); } catch (InterruptedException e) { break; } } runOnUiThread(this::loadLibrary); }))
            .setNegativeButton("Cancel", null).show();
    }
    void exportDialog(JSONObject s) {
        String name = s.optString("name"); boolean pts = s.optLong("points", -1) > 0, raw = s.optBoolean("raw");
        String[] items = {"Point cloud (.ply)", "Mesh (.ply): a surface built from the scan (older scans: Replay once first for the good one)", "Scan images: every frame, to re-process on a PC (large)"}; boolean[] on = {pts, false, false};
        new AlertDialog.Builder(this).setTitle("Export " + when(name)).setMultiChoiceItems(items, on, (d, i, c) -> on[i] = c)
            .setPositiveButton("Export", (d, w) -> {
                StringBuilder p = new StringBuilder(); if (on[0] && pts) p.append("cloud,"); if (on[1] && pts) p.append("mesh,"); if (on[2] && raw) p.append("images,"); if (p.length() == 0) { toast("Nothing to export"); return; }
                AlertDialog prog = new AlertDialog.Builder(this).setTitle("Exporting").setMessage("Starting…").setCancelable(false).show();
                io.post(() -> { eng.cmd("export", name + ":" + p.substring(0, p.length() - 1));
                    for (int i = 0; i < 3600; i++) { JSONObject x = eng.json("/status?quiet=1"); JSONObject e = x == null ? null : x.optJSONObject("export");
                        if (e != null && e.optString("name").equals(name) && (e.optString("state").equals("done") || e.optString("state").equals("failed"))) { exported(e); runOnUiThread(prog::dismiss); return; }
                        if (e != null && e.optString("state").equals("busy")) { int pc = e.optInt("pct"); runOnUiThread(() -> prog.setMessage("Exporting… " + pc + "%")); }
                        try { Thread.sleep(500); } catch (InterruptedException ie) { break; } }
                    runOnUiThread(prog::dismiss); });
            }).setNegativeButton("Cancel", null).show();
    }
    void exported(JSONObject e) {
        if (e.optString("state").equals("failed")) { toast("Export failed: " + e.optString("error")); return; }
        String path = e.optString("file"), shown = path.startsWith("/data/media/0/") ? path.substring(14) : path; File f = new File(path), ext = getExternalFilesDir(null);
        if (ext != null && path.startsWith(ext.getPath())) { try { shown = "Download/" + toDownloads(f); f.delete(); } catch (IOException x) { shown = path + " (couldn't copy to Download: " + x.getMessage() + ")"; } }   // no root: from our folder to Download
        toast("Saved to " + shown);
    }
    String toDownloads(File f) throws IOException {
        ContentValues v = new ContentValues(); v.put(MediaStore.Downloads.DISPLAY_NAME, f.getName()); v.put(MediaStore.Downloads.RELATIVE_PATH, "Download/"); v.put(MediaStore.Downloads.MIME_TYPE, f.getName().endsWith(".zip") ? "application/zip" : "application/octet-stream");
        Uri u = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v); if (u == null) throw new IOException("MediaStore refused");
        try (InputStream in = new FileInputStream(f); OutputStream out = getContentResolver().openOutputStream(u)) { byte[] b = new byte[1 << 20]; int k; while ((k = in.read(b)) > 0) out.write(b, 0, k); }
        return f.getName();
    }

    // ------------------------------------------------------------------ 3D viewer of a saved scan
    View viewer; CloudView viewCloud; TextView viewTitle; float[] vPos; int vN; boolean plain; float vSize = 1.2f, vz0, vz1; float[] vBox;
    void buildViewer() {
        FrameLayout f = new FrameLayout(this); viewCloud = new CloudView(this); f.addView(viewCloud, new FrameLayout.LayoutParams(-1, -1));
        LinearLayout top = row(); top.setPadding(dp(10), dp(10), dp(10), 0); top.addView(btn("← List", v -> show(Screen.LIBRARY)), gap()); viewTitle = text(13, TEXT); viewTitle.setBackground(round(PANEL, 0, 10)); viewTitle.setPadding(dp(10), dp(8), dp(10), dp(8)); viewTitle.setSingleLine(true); top.addView(viewTitle, new LinearLayout.LayoutParams(0, -2, 1));
        f.addView(top, new FrameLayout.LayoutParams(-1, -2, Gravity.TOP));
        LinearLayout bot = row(); bot.setGravity(Gravity.CENTER); bot.setPadding(dp(10), 0, dp(10), dp(12));
        bot.addView(btn("Dots −", v -> { vSize = Math.max(.3f, vSize / 1.3f); viewCloud.setPointMm(vSize); }), gap()); bot.addView(btn("Dots +", v -> { vSize = Math.min(8, vSize * 1.3f); viewCloud.setPointMm(vSize); }), gap());
        bot.addView(btn("Colour", v -> { plain = !plain; viewCloud.setColours(colours()); }), gap()); bot.addView(btn("Reset view", v -> resetViewer()));
        f.addView(bot, new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM)); viewer = f; root.addView(f, new FrameLayout.LayoutParams(-1, -1));
    }
    void openViewer(String name, String title) {
        viewTitle.setText("Loading " + title + "…"); viewCloud.clear(); show(Screen.VIEWER);
        io.post(() -> { Engine.Res r = eng.call("GET /cloud?name=" + name + "&max=2000000"); if (r == null || r.code != 200 || r.body.length < 4) { runOnUiThread(() -> viewTitle.setText("Could not load it")); return; }
            int n = u32(r.body, 0); float[] raw = floats(r.body, 4, 3 * n), p = new float[3 * n]; for (int i = 0; i < n; i++) { p[3 * i] = raw[3 * i]; p[3 * i + 1] = raw[3 * i + 2]; p[3 * i + 2] = -raw[3 * i + 1]; }   // scanner world (y down, z ahead) -> z up
            int st = Math.max(1, n / 20000), m = (n + st - 1) / st; float[][] s = new float[3][m]; for (int a = 0; a < 3; a++) { for (int i = 0, k = 0; i < n && k < m; i += st) s[a][k++] = p[3 * i + a]; Arrays.sort(s[a]); }
            vPos = p; vN = n; vBox = new float[]{s[0][m / 100], s[1][m / 100], s[2][m / 100], s[0][m * 99 / 100], s[1][m * 99 / 100], s[2][m * 99 / 100]}; vz0 = s[2][m * 2 / 100]; vz1 = s[2][m * 98 / 100];
            viewCloud.set(p, colours(), n); viewCloud.setPointMm(vSize); runOnUiThread(() -> { viewTitle.setText(title); resetViewer(); }); });
    }
    void resetViewer() { if (vBox == null) return; float r = (float) Math.sqrt(Math.pow(vBox[3] - vBox[0], 2) + Math.pow(vBox[4] - vBox[1], 2) + Math.pow(vBox[5] - vBox[2], 2)) / 2; viewCloud.fit((vBox[0] + vBox[3]) / 2, (vBox[1] + vBox[4]) / 2, (vBox[2] + vBox[5]) / 2, r); }
    byte[] colours() {                                                                              // by height (blue low -> red high), or plain grey
        byte[] c = new byte[3 * Math.max(vN, 1)]; float[][] ramp = {{.19f, .35f, .85f}, {.1f, .7f, .85f}, {.2f, .75f, .35f}, {.95f, .8f, .2f}, {.9f, .3f, .25f}};
        for (int i = 0; i < vN; i++) { float t = Math.max(0, Math.min(1, (vPos[3 * i + 2] - vz0) / Math.max(vz1 - vz0, 1e-3f))), r, g, b;
            if (plain) { r = .55f + .4f * t; g = .58f + .4f * t; b = .62f + .38f * t; } else { float x = t * 4; int k = Math.min(3, (int) x); float f = x - k; r = ramp[k][0] + f * (ramp[k + 1][0] - ramp[k][0]); g = ramp[k][1] + f * (ramp[k + 1][1] - ramp[k][1]); b = ramp[k][2] + f * (ramp[k + 1][2] - ramp[k][2]); }
            c[3 * i] = (byte) (r * 255); c[3 * i + 1] = (byte) (g * 255); c[3 * i + 2] = (byte) (b * 255); }
        return c;
    }

    // ------------------------------------------------------------------ calibration (a page: both camera pictures with the detected board)
    WebView calib;
    View calibView() {
        if (calib == null) {
            calib = new WebView(this); calib.setBackgroundColor(BG); calib.getSettings().setJavaScriptEnabled(true); calib.getSettings().setDomStorageEnabled(true); calib.setWebChromeClient(new WebChromeClient());
            calib.setWebViewClient(new WebViewClient() { @Override public boolean shouldOverrideUrlLoading(WebView v, WebResourceRequest r) {      // its links to the other screens open them natively
                String u = r.getUrl().getPath(); if (u == null) return true; if (u.endsWith("library.html")) { libBack = Screen.CALIB; show(Screen.LIBRARY); return true; } if (u.equals("/") || u.endsWith("index.html")) { show(Screen.SCAN); return true; } return !"127.0.0.1".equals(r.getUrl().getHost()); } });
            root.addView(calib, new FrameLayout.LayoutParams(-1, -1));
        }
        calib.loadUrl("http://127.0.0.1:8765/calibrate.html"); return calib;
    }

    // ------------------------------------------------------------------ laser check: focus the lasers on a wall
    View laserV; TextView lcBig, lcInfo, lcWarn; Spark lcSpark; Button lcA, lcB; char lcWhich = 'A'; boolean lcPolling;
    void buildLaser() {
        LinearLayout l = col(); l.setPadding(dp(16), dp(16), dp(16), dp(16));
        LinearLayout h = row(); TextView t = text(22, Color.WHITE); t.setTypeface(Typeface.DEFAULT_BOLD); t.setText("Laser check"); h.addView(t, new LinearLayout.LayoutParams(0, -2, 1)); h.addView(btn("Done", v -> show(Screen.MENU))); l.addView(h);
        TextView tip = text(14, MUTED); tip.setPadding(0, dp(8), 0, dp(12)); tip.setText("Point the rig square at a flat, light wall about 40 cm away. One laser shines at a time. Turn that laser's focus slowly and watch the width: the smaller, the sharper. The graph marks the best so far, so you can tell when you've gone past it and come back.");
        l.addView(tip);
        LinearLayout b = row(); lcA = btn("Laser A", v -> openLaser('A')); lcB = btn("Laser B", v -> openLaser('B')); b.addView(lcA, gap()); b.addView(lcB, gap()); l.addView(b);
        lcBig = text(46, Color.WHITE); lcBig.setTypeface(Typeface.DEFAULT_BOLD); lcBig.setPadding(0, dp(18), 0, 0); l.addView(lcBig);
        lcInfo = text(14, TEXT); lcInfo.setTypeface(Typeface.MONOSPACE); lcInfo.setPadding(0, dp(6), 0, dp(6)); l.addView(lcInfo);
        lcWarn = text(15, YEL); l.addView(lcWarn);
        lcSpark = new Spark(); LinearLayout.LayoutParams sp = new LinearLayout.LayoutParams(-1, dp(170)); sp.topMargin = dp(12); l.addView(lcSpark, sp);
        laserV = l; root.addView(l, new FrameLayout.LayoutParams(-1, -1));
    }
    void openLaser(char w) { lcWhich = w; lcA.setTextColor(w == 'A' ? GRN : TEXT); lcB.setTextColor(w == 'B' ? GRN : TEXT); lcBig.setText("…"); lcInfo.setText(""); lcWarn.setText(""); lcSpark.set(new float[0], 0);
        io.post(() -> eng.cmd("laser_check", String.valueOf(w))); pollLaser(); }
    void pollLaser() {
        if (screen != Screen.LASER || lcPolling) return; lcPolling = true;
        io.post(() -> { JSONObject j = eng.json("/lasercheck"); runOnUiThread(() -> { lcPolling = false; if (j != null) laserUi(j); if (screen == Screen.LASER) io.postDelayed(() -> runOnUiThread(this::pollLaser), 250); }); }); }
    void laserUi(JSONObject j) {
        JSONArray c = j.optJSONArray("cams"); if (c == null || c.length() < 2) return; JSONObject a = c.optJSONObject(0), b = c.optJSONObject(1);
        double wa = a.optDouble("width_px"), wb = b.optDouble("width_px"), ma = a.optDouble("width_mm"), mb = b.optDouble("width_mm"), best = j.optDouble("best_px"), dist = j.optDouble("dist_mm"), flat = j.optDouble("flat_mm");
        int n = 0; double px = 0, mm = 0; if (wa > 0) { px += wa; mm += ma; n++; } if (wb > 0) { px += wb; mm += mb; n++; }
        if (n == 0) { lcBig.setText("no line"); lcBig.setTextColor(MUTED); } else { px /= n; mm /= n; lcBig.setText(mm > 0 ? String.format(Locale.US, "%.2f mm", mm) : String.format(Locale.US, "%.1f px", px)); lcBig.setTextColor(best > 0 && px <= best * 1.05 ? GRN : Color.WHITE); }
        lcInfo.setText(String.format(Locale.US, "Camera A  %s\nCamera B  %s\nWall      %s\nBest      %s",
            wa > 0 ? String.format(Locale.US, "%.1f px · %.2f mm · brightness %d", wa, ma, a.optInt("peak")) : "no line",
            wb > 0 ? String.format(Locale.US, "%.1f px · %.2f mm · brightness %d", wb, mb, b.optInt("peak")) : "no line",
            flat > 0 ? String.format(Locale.US, "%.3f mm noise at %.0f mm", flat, dist) : "-", best > 0 ? String.format(Locale.US, "%.1f px", best) : "-"));
        StringBuilder w = new StringBuilder();
        if (j.optInt("frames") == 0) w.append("Waiting for the cameras (is the rig plugged in?)\n");
        else if (n == 0) w.append("No laser line seen: aim it at the wall, and check the laser is on.\n");
        if (a.optDouble("clipped") > .2 || b.optDouble("clipped") > .2) w.append("The line is too bright (it clips), which makes it look wider: use a darker wall, or lower the exposure in Cameras.\n");
        if (dist > 0 && (dist < 330 || dist > 470)) w.append(String.format(Locale.US, "Move to about 40 cm from the wall (now %.0f cm).\n", dist / 10));
        lcWarn.setText(w.toString().trim());
        JSONArray hs = j.optJSONArray("hist"); float[] hv = new float[hs == null ? 0 : hs.length()]; for (int i = 0; i < hv.length; i++) hv[i] = (float) hs.optDouble(i); lcSpark.set(hv, (float) best);
    }
    /** Width over the last minute, with the best-so-far line. */
    class Spark extends View {
        float[] v = new float[0]; float best; final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        Spark() { super(Main.this); setBackground(round(0xff1d232b, 0, 10)); }
        void set(float[] h, float b) { v = h; best = b; invalidate(); }
        @Override protected void onDraw(Canvas g) {
            float W = getWidth(), H = getHeight(), pad = dp(10); p.setTextSize(dp(12)); p.setColor(MUTED); g.drawText("line width, last minute (lower = sharper)", pad, pad + dp(10), p); if (v.length < 2) return;
            float lo = Float.MAX_VALUE, hi = 0; for (float x : v) { lo = Math.min(lo, x); hi = Math.max(hi, x); } lo = Math.max(0, lo - .5f); hi += .5f; float top = pad + dp(18), bot = H - pad;
            if (best > 0) { float y = bot - (best - lo) / (hi - lo) * (bot - top); p.setColor(GRN); p.setStrokeWidth(dp(1)); g.drawLine(pad, y, W - pad, y, p); g.drawText(String.format(Locale.US, "best %.1f px", best), W - pad - dp(80), y - dp(4), p); }
            p.setColor(Color.WHITE); p.setStrokeWidth(dp(2)); for (int i = 1; i < v.length; i++) { float x0 = pad + (i - 1) * (W - 2 * pad) / (v.length - 1), x1 = pad + i * (W - 2 * pad) / (v.length - 1);
                g.drawLine(x0, bot - (v[i - 1] - lo) / (hi - lo) * (bot - top), x1, bot - (v[i] - lo) / (hi - lo) * (bot - top), p); } }
    }

    // ------------------------------------------------------------------ navigation + lifecycle
    @SuppressWarnings("deprecation") @Override public void onBackPressed() {
        if (screen == Screen.SCAN && camsOpen) { closeCams(); return; }
        if (screen == Screen.VIEWER) { show(Screen.LIBRARY); return; }
        if (screen == Screen.LIBRARY) { show(libBack == Screen.LIBRARY ? Screen.MENU : libBack); return; }
        if (screen == Screen.LASER) { show(Screen.MENU); return; }
        if (screen == Screen.CALIB) { io.post(() -> eng.cmd("cal_stop", "")); calib.loadUrl("about:blank"); show(Screen.MENU); return; }
        if (screen == Screen.SCAN) {
            String s = st == null ? "" : st.optString("state");
            if ((s.equals("scanning") || s.equals("finishing")) && !st.optString("replay").isEmpty()) { io.post(() -> eng.cmd("stop", "")); show(Screen.MENU); return; }      // a replay: nothing to save, just stop it
            if (s.equals("scanning") || s.equals("finishing")) { new AlertDialog.Builder(this).setTitle("A scan is running").setMessage("Stop it and save what you have?").setPositiveButton("Stop + save", (d, w) -> { io.post(() -> eng.cmd("stop", "")); show(Screen.MENU); }).setNegativeButton("Keep scanning", null).show(); return; }
            show(Screen.MENU); return;
        }
        super.onBackPressed();
    }
    @Override public void onRequestPermissionsResult(int code, String[] perms, int[] res) { if (eng.camLatch != null) eng.camLatch.countDown(); }
    @Override protected void onResume() { super.onResume(); resumed = true; if (screen == Screen.SCAN) { scanCloud.onResume(); pollScan(); if (camsOpen) pollPics(); } if (screen == Screen.VIEWER) viewCloud.onResume(); }
    @Override protected void onPause() { super.onPause(); resumed = false; scanCloud.onPause(); viewCloud.onPause(); }      // no polling in the background: the engine rests the rig after 20 s
    // the engine stops when the last window of the app is gone (a quick close + reopen must not stop the new one's engine)
    static int windows = 0;
    @Override protected void onDestroy() { super.onDestroy(); synchronized (Engine.LIFE) { windows--; } if (isFinishing()) new Thread(() -> { try { Thread.sleep(1500); } catch (InterruptedException e) { }
        synchronized (Engine.LIFE) { if (windows == 0) eng.stop(); } }).start(); }
}
